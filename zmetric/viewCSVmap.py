#!/usr/bin/env python3
"""Open3D viewer for saved topological maps (divider_room).

Shows nodes + edges of the saved map with the mapping_node colouring:
  blue    traversable
  grey    traversable, no normal
  orange  not traversable (was red)
  green   traversal boundary (traversable contour, or neighbour differs in traversability)

The disappearing_wall region is drawn as a translucent red box with an outline. Nodes
inside it (leftover ghost nodes) are drawn bigger and bright magenta.
The box is exactly the region the counting script tests, so the two always agree.

Usage:
  python3 view_map.py [RUN_DIR] [--layers 0 1 2] [--world] [--pad 0.1]
"""
import argparse
from pathlib import Path

import numpy as np
import pandas as pd
import open3d as o3d
from open3d.visualization import rendering

# ----------------------------------------------------------------- defaults
BOXES_FILE = Path("/home/faza/topoMapWs/src/scenarios/groundTruths/divider_room.boxes")
# DEFAULT_RUN = Path("/home/faza/topoMapWs/zused/one80/wdivider_ideal_atc_free_20261203_062200")
# DEFAULT_RUN = Path("/home/faza/topoMapWs/zused/one80/wdivider_ideal_atc_nofree_20261203_062348")
# DEFAULT_RUN = Path("/home/faza/topoMapWs/zused/one80/wdivider_ideal_mlatc_free_20261203_062234")
# DEFAULT_RUN = Path("/home/faza/topoMapWs/zused/one80/wdivider_ideal_mlatc_nofree_20261203_062309")

DEFAULT_RUN = Path("/home/faza/topoMapWs/zused/point3/wdivider_ideal_mlatc_free_20261203_024322")

WALL_NAME = "disappearing_wall"
PAD = 0.0                 # box margin [m]; x/z grow, y shrinks (end faces touch dividers)
FLOOR_CLEARANCE = 0.15    # nodes this close to the wall bottom are floor, ignored
LAYER_Z_OFFSET = 3.0      # same as layer_z_offset in mapping_node

COL_TRAV = (0.0, 0.0, 1.0)
COL_NONORMAL = (0.6, 0.6, 0.6)
COL_UNTRAV = (1.0, 0.10, 0.0)      # orange instead of red
COL_BOUNDARY = (0.0, 1.0, 0.0)
COL_LEAK = (1.0, 0.1, 1.0)         # bright magenta: should not exist
COL_BOX = (1.0, 0.0, 0.0, 0.22)
LAYER_PALETTE = [(1.0, 0.5, 0.0), (0.8, 0.0, 0.8), (0.0, 0.8, 0.8), (1.0, 1.0, 0.0)]
# ---------------------------------------------------------------------------


def load_boxes(path):
    boxes = {}
    for line in open(path):
        t = line.split()    
        if not t or t[0].startswith("#"):
            continue
        v = np.array(list(map(float, t[1:16])))
        boxes[t[0]] = (v[0:3], v[3:12].reshape(3, 3), v[12:15])
    return boxes


def find_layer_files(run, layer):
    """Prefer the final map, fall back to the live-saved one."""
    for stem in (f"map_final_layer{layer}", f"map_layer{layer}"):
        n, e = run / f"{stem}_nodes.csv", run / f"{stem}_edges.csv"
        if n.is_file():
            return n, (e if e.is_file() else None)
    return None, None


def node_colors(df, edges, attributes):
    n = len(df)
    if not attributes:
        return None
    trav = df["traversable"].to_numpy() != 0
    contour = df["contour"].to_numpy() != 0
    normals = df[["nx", "ny", "nz"]].to_numpy(float)

    boundary = trav & contour
    if edges is not None and len(edges):
        idx = {nid: i for i, nid in enumerate(df["id"].to_numpy())}
        for a, b in edges:
            ia, ib = idx.get(a), idx.get(b)
            if ia is not None and ib is not None and trav[ia] != trav[ib]:
                boundary[ia] = boundary[ib] = True

    col = np.tile(COL_TRAV, (n, 1))
    col[np.linalg.norm(normals, axis=1) <= 1e-8] = COL_NONORMAL
    col[~trav] = COL_UNTRAV
    col[boundary] = COL_BOUNDARY
    return col


def wall_region(box, pad):
    """Local-frame bounds of the region the counting script tests."""
    centre, rot, half = box
    lo = np.array([-(half[0] + pad), -(half[1] - pad), -half[2] + FLOOR_CLEARANCE])
    hi = np.array([half[0] + pad, half[1] - pad, half[2] + pad])
    return centre, rot, lo, hi


def inside(xyz, region):
    centre, rot, lo, hi = region
    local = (xyz - centre) @ rot
    return np.all((local >= lo) & (local <= hi), axis=1)


def box_mesh(region):
    centre, rot, lo, hi = region
    size = hi - lo
    mesh = o3d.geometry.TriangleMesh.create_box(*size)
    mesh.translate(-size / 2.0)                  # centre on origin
    mesh.translate((lo + hi) / 2.0, relative=True)   # to local box centre
    mesh.rotate(rot, center=(0, 0, 0))
    mesh.translate(centre, relative=True)
    mesh.compute_vertex_normals()
    return mesh


def mat_points(size):
    m = rendering.MaterialRecord()
    m.shader = "defaultUnlit"
    m.point_size = float(size)
    return m


def mat_lines(width):
    m = rendering.MaterialRecord()
    m.shader = "unlitLine"
    m.line_width = float(width)
    return m


def mat_translucent(rgba):
    m = rendering.MaterialRecord()
    m.shader = "defaultLitTransparency"
    m.base_color = rgba
    return m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run", nargs="?", type=Path, default=DEFAULT_RUN)
    ap.add_argument("--layers", type=int, nargs="+", default=[0],
                    help="layer files to show (mlatc: 0 1 2 ...)")
    ap.add_argument("--boxes", default=str(BOXES_FILE),
                    help="world boxes file; pass an empty value to disable box display")
    ap.add_argument("--pad", type=float, default=PAD)
    ap.add_argument("--world", action="store_true", help="also draw all world boxes (grey)")
    ap.add_argument("--node-size", type=float, default=150.0)
    args = ap.parse_args()

    boxes = load_boxes(Path(args.boxes)) if args.boxes else {}
    if boxes and WALL_NAME not in boxes:
        raise SystemExit(f"box '{WALL_NAME}' not found in {args.boxes}")
    region = wall_region(boxes[WALL_NAME], args.pad) if WALL_NAME in boxes else None

    geoms = []
    all_pts = []

    for layer in args.layers:
        nodes_csv, edges_csv = find_layer_files(args.run, layer)
        if nodes_csv is None:
            print(f"[skip] layer {layer}: no csv in {args.run}")
            continue
        df = pd.read_csv(nodes_csv)
        xyz = df[["x", "y", "z"]].to_numpy(float)
        edges = pd.read_csv(edges_csv).to_numpy() if edges_csv else None
        shown = xyz + np.array([0.0, 0.0, layer * LAYER_Z_OFFSET])

        col = node_colors(df, edges, attributes=(layer == 0))
        if col is None:
            col = np.tile(LAYER_PALETTE[max(layer - 1, 0) % len(LAYER_PALETTE)], (len(df), 1))

        # leftover check on layer 0 only (that is the layer the wall test is for)
        leak = inside(xyz, region) if layer == 0 and region is not None else np.zeros(len(df), bool)
        if layer == 0 and region is not None:
            print(f"layer {layer}: {int(leak.sum())} nodes inside {WALL_NAME} (of {len(df)})")

        pc = o3d.geometry.PointCloud()
        pc.points = o3d.utility.Vector3dVector(shown[~leak])
        pc.colors = o3d.utility.Vector3dVector(col[~leak])
        geoms.append({"name": f"nodes_L{layer}", "geometry": pc,
                      "material": mat_points(args.node_size)})

        if leak.any():
            lk = o3d.geometry.PointCloud()
            lk.points = o3d.utility.Vector3dVector(shown[leak])
            lk.paint_uniform_color(COL_LEAK)
            geoms.append({"name": "LEFTOVER_in_wall", "geometry": lk,
                          "material": mat_points(args.node_size * 2.5)})

        if edges is not None and len(edges):
            idx = {nid: i for i, nid in enumerate(df["id"].to_numpy())}
            pairs = [(idx[a], idx[b]) for a, b in edges if a in idx and b in idx]
            if pairs:
                ls = o3d.geometry.LineSet()
                ls.points = o3d.utility.Vector3dVector(shown)
                ls.lines = o3d.utility.Vector2iVector(np.array(pairs, dtype=np.int32))
                p = np.array(pairs)
                ls.colors = o3d.utility.Vector3dVector((col[p[:, 0]] + col[p[:, 1]]) * 0.5)
                geoms.append({"name": f"edges_L{layer}", "geometry": ls,
                              "material": mat_lines(1.5)})

        all_pts.append(shown)

    if not all_pts:
        raise SystemExit("nothing to show (check run dir / layers)")

    if region is not None:
        mesh = box_mesh(region)
        geoms.append({"name": "disappearing_wall_box", "geometry": mesh,
                      "material": mat_translucent(COL_BOX)})
        outline = o3d.geometry.LineSet.create_from_triangle_mesh(mesh)
        outline.paint_uniform_color((1.0, 0.0, 0.0))
        geoms.append({"name": "disappearing_wall_outline", "geometry": outline,
                      "material": mat_lines(3.0)})

    if args.world:
        for name, (c, r, h) in boxes.items():
            obb = o3d.geometry.OrientedBoundingBox(c, r, 2.0 * h)
            ls = o3d.geometry.LineSet.create_from_oriented_bounding_box(obb)
            ls.paint_uniform_color((0.5, 0.5, 0.5))
            geoms.append({"name": f"world_{name}", "geometry": ls, "material": mat_lines(1.0)})

    pts = np.vstack(all_pts)
    centre = (pts.min(0) + pts.max(0)) / 2.0
    span = float(np.max(pts.max(0) - pts.min(0)))
    eye = centre + np.array([0.0, -0.8 * span, 0.9 * span])

    o3d.visualization.draw(
        geoms, title=f"map: {args.run.name}", width=1400, height=900,
        bg_color=(0.08, 0.08, 0.1, 1.0), show_skybox=False,
        lookat=centre, eye=eye, up=[0.0, 0.0, 1.0],
    )


if __name__ == "__main__":
    main()