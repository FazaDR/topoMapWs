#!/usr/bin/env python3
"""Count and visualize map nodes left inside divider_room's removed wall."""
import csv
from pathlib import Path
 
import numpy as np
 
REPO_ROOT = Path(__file__).resolve().parents[1]
BOXES_FILE = REPO_ROOT / "src" / "scenarios" / "groundTruths" / "divider_room.boxes"
WALL_NAME = "disappearing_wall"
 
BASE = REPO_ROOT / "zused" / "new"
RUN_GLOB = "wdivider_ideal_*"  # evaluate every matching run folder in BASE
NODE_FILES = ["map_final_layer0_nodes.csv", "map_layer0_nodes.csv"]
EDGE_FILES = ["map_final_layer0_edges.csv", "map_layer0_edges.csv"]
TOL = 0.05              # box margin [m]
FLOOR_CLEARANCE = 0.15  # ignore floor nodes
SHOW_OPEN3D = True
SHOW_EDGES = True
 
 
def load_box(path, name):
    with path.open() as f:
        lines = f.readlines()
    for line in lines:
        t = line.split()
        if t and t[0] == name:
            v = np.array(list(map(float, t[1:16])))
            return v[0:3], v[3:12].reshape(3, 3), v[12:15]
    raise SystemExit(f"box '{name}' not found in {path}")
 
 
def load_map(run):
    node_file = next((run / name for name in NODE_FILES if (run / name).is_file()), None)
    if node_file is None:
        return None

    with node_file.open(newline="") as f:
        rows = list(csv.DictReader(f))
    ids = np.asarray([int(row["id"]) for row in rows], dtype=np.int64)
    xyz = np.asarray([[float(row[k]) for k in ("x", "y", "z")] for row in rows], dtype=float)
    traversable = np.asarray([float(row.get("traversable", 1)) > 0.5 for row in rows])
    edge_file = next((run / name for name in EDGE_FILES if (run / name).is_file()), None)
    edges = []
    if edge_file is not None:
        id_to_index = {int(node_id): i for i, node_id in enumerate(ids)}
        with edge_file.open(newline="") as f:
            for row in csv.DictReader(f):
                a, b = id_to_index.get(int(row["a"])), id_to_index.get(int(row["b"]))
                if a is not None and b is not None and a != b:
                    edges.append((a, b))
    return xyz, traversable, np.asarray(edges, dtype=np.int32).reshape(-1, 2)


def inside_mask(xyz, box):
    centre, rot, half = box
    lx, ly, lz = ((xyz - centre) @ rot).T
    return (
        (np.abs(lx) <= half[0] + TOL)
        & (np.abs(ly) <= half[1] - TOL)
        & (lz >= -half[2] + FLOOR_CLEARANCE)
        & (lz <= half[2] + TOL)
    )


def visualize_map(run, xyz, traversable, edges, selected, box, count):
    import open3d as o3d
    from open3d.visualization import rendering

    geoms = []
    colors = np.tile((0.20, 0.55, 0.95), (len(xyz), 1))
    colors[~traversable] = (0.55, 0.55, 0.58)
    colors[selected] = (1.0, 0.12, 0.04)
    nodes = o3d.geometry.PointCloud()
    nodes.points = o3d.utility.Vector3dVector(xyz)
    nodes.colors = o3d.utility.Vector3dVector(colors)
    node_material = rendering.MaterialRecord()
    node_material.shader = "defaultUnlit"
    node_material.point_size = 999999.0
    geoms.append({"name": "map_nodes", "geometry": nodes, "material": node_material})

    if SHOW_EDGES and len(edges):
        graph = o3d.geometry.LineSet()
        graph.points = o3d.utility.Vector3dVector(xyz)
        graph.lines = o3d.utility.Vector2iVector(edges)
        graph.colors = o3d.utility.Vector3dVector(
            np.tile((0.24, 0.24, 0.27), (len(edges), 1))
        )
        edge_material = rendering.MaterialRecord()
        edge_material.shader = "unlitLine"
        edge_material.line_width = 1.0
        geoms.append({"name": "map_edges", "geometry": graph, "material": edge_material})

    centre, rotation, half = box
    corners_local = np.asarray([
        (sx * half[0], sy * half[1], sz * half[2])
        for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)
    ])
    corners = corners_local @ rotation.T + centre
    box_lines = np.asarray([
        (0, 1), (0, 2), (0, 4), (1, 3), (1, 5), (2, 3),
        (2, 6), (3, 7), (4, 5), (4, 6), (5, 7), (6, 7),
    ], dtype=np.int32)
    wall = o3d.geometry.LineSet()
    wall.points = o3d.utility.Vector3dVector(corners)
    wall.lines = o3d.utility.Vector2iVector(box_lines)
    wall.colors = o3d.utility.Vector3dVector(np.tile((1.0, 0.85, 0.0), (len(box_lines), 1)))
    wall_material = rendering.MaterialRecord()
    wall_material.shader = "unlitLine"
    wall_material.line_width = 3.0
    geoms.append({"name": "removed_wall_box", "geometry": wall, "material": wall_material})

    centre_view = (xyz.min(axis=0) + xyz.max(axis=0)) / 2.0
    span = max(float(np.ptp(xyz, axis=0).max()), 1.0)
    eye = centre_view + np.array((0.0, -0.9 * span, 0.9 * span))
    o3d.visualization.draw(
        geoms, title=f"{run.name} — {count} nodes in removed wall",
        width=1400, height=900, bg_color=(0.02, 0.02, 0.025, 1.0),
        lookat=centre_view, eye=eye, up=(0.0, 0.0, 1.0), show_skybox=False,
    )


def main():
    wall = load_box(BOXES_FILE, WALL_NAME)
    runs = sorted(
        run for run in BASE.glob(RUN_GLOB)
        if run.is_dir() and any((run / name).is_file() for name in NODE_FILES)
    )
    if not runs:
        raise SystemExit(f"No run folders with node CSVs found under {BASE} matching {RUN_GLOB!r}")

    results = []
    for run in runs:
        loaded = load_map(run)
        if loaded is None:
            print(f"{run.name}: no nodes csv")
            continue
        xyz, traversable, edges = loaded
        selected = inside_mask(xyz, wall)
        count = int(selected.sum())
        results.append((run.name, count, len(xyz)))
        print(f"{run.name}: {count} nodes in wall (of {len(xyz)})")
        if SHOW_OPEN3D:
            visualize_map(run, xyz, traversable, edges, selected, wall, count)

    print("\nSummary")
    for name, count, total in results:
        print(f"{name}: {count}/{total} ({100.0 * count / total:.2f}%)")
 
 
if __name__ == "__main__":
    main()
 