#!/usr/bin/env python3
"""
Graph path-length evaluation for saved mapper runs (layer 0 = fine layer), divider_room style.
 
Question answered: "after the whole run, how long is the shortest path the topological map offers
from the START to the END (the waypoint just before the route reverses), for a robot of a given
size / clearance?"  A map that kept stale nodes of the removed wall should offer no path through the
gap (or a long detour); a map that adapted should offer a path close to the optimum.
 
For every run folder (map_final_layer0_nodes/edges.csv or map_layer0_*, params.txt):
  - keep only nodes a robot could stand on: floor nodes, traversable, and with enough clearance
      * "gt"  mode : >= r_infl from the TRUE final walls (removed wall excluded)
      * "map" mode : >= MAP_NODE_CLEARANCE + clearance from untraversable map nodes
      * "both"     : both (default)
  - keep only edges between kept nodes that do not pass within r_infl of a true wall
  - Dijkstra from the node nearest START to the node nearest END  ->  path length
  - reference lengths on the true geometry (occupancy grid, same r_infl), with the wall removed and
    with the wall present, so you can see whether the removal changes the optimum at all
r_infl = robot_radius + clearance. Several clearances can be swept in one call.
 
Run with `python pathLen.py`; edit the configuration values below to control evaluation.
"""
import csv
import json
import re
from pathlib import Path
 
import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra
from scipy.spatial import cKDTree
 
# ============================ CONFIG (edit here) ============================
REPO_ROOT = Path(__file__).resolve().parents[1]
RUN_ROOT = REPO_ROOT / "zused" / "new"
RUN_GLOB = "*divider*"
RUN_NAME = None                # exact folder name to evaluate; None -> all matching runs
OPEN3D = True                  # show an Open3D window for each selected run
GT_PATH = REPO_ROOT / "src" / "scenarios" / "groundTruths" / "gt_divider.npz"
MISSION_FILE = REPO_ROOT / "src" / "scenarios" / "worlds" / "divider_room.mission.yaml"
OUT_DIR = None                  # None -> RUN_ROOT / "eval_path"
 
SPAWN_XY = (-3.10, -4.0)        # divider_room spawn (simulation.launch.py); mission waypoints are relative to it
REMOVED_BOX = "disappearing_wall"
START = None                    # (x, y) world override; None -> spawn
END = None                      # (x, y) world override; None -> waypoint just before the route reverses
END_INDEX = None                # waypoint index override (0-based, in the mission list)
 
ROBOT_RADIUS = 0.4              # [m] circumscribed radius of the carrier (box 0.30 x 0.20 -> ~0.2)
ROBOT_SIZE = None                # optional footprint (length, width); overrides ROBOT_RADIUS
CLEARANCES = [0.0]              # [m] extra margin(s); r_infl = radius + clearance
MODE = "map"                   # gt | map | both
MAP_NODE_CLEARANCE = 0.40       # [m] clearance from untraversable map nodes; GT keeps full robot radius
IGNORE_TRAVERSABLE = False      # True: use every floor node regardless of the traversable flag
START_SNAP_RADIUS = 1.5         # [m] search radius for a connected start node
START_SEARCH_OFFSET = (0.0, 0.0)  # XY offset for node search; distance is still measured from START
END_SNAP_RADIUS = 0.6           # [m] end must have a valid node within this distance
REF_RES = 0.05                  # [m] reference occupancy grid resolution
FLOOR_TOP_MAX = 0.05            # box whose highest point is below this is "floor"
FLOOR_NODE_Z_MAX = 0.25         # floor node if z - floor_top <= this
TEST_H = 0.3                    # height above floor where wall footprints are tested
PLOT = True
# ============================================================================
 
 
# ------------------------------ geometry ------------------------------------
def inside_boxes(p, C, R, H, tol=0.0):
    hit = np.zeros(len(p), bool)
    for c, r, h in zip(C, R, H):
        hit |= (np.abs((p - c) @ r) <= h + tol).all(axis=1)
    return hit
 
 
def signed_dist_to_boxes(p, C, R, H):
    """Signed distance (negative inside) to the nearest box."""
    best = np.full(len(p), np.inf)
    for c, r, h in zip(C, R, H):
        q = np.abs((p - c) @ r) - h
        sd = np.linalg.norm(np.maximum(q, 0.0), axis=1) + np.minimum(q.max(axis=1), 0.0)
        best = np.minimum(best, sd)
    return best
 
 
def segments_hit_boxes(A, B, C, R, H, infl):
    """Vectorised slab test: does segment A[i]->B[i] touch any box inflated by infl?"""
    hit = np.zeros(len(A), bool)
    for c, r, h in zip(C, R, H):
        la, lb = (A - c) @ r, (B - c) @ r
        d = lb - la
        hh = h + infl
        t0 = np.zeros(len(A))
        t1 = np.ones(len(A))
        ok = np.ones(len(A), bool)
        for i in range(3):
            par = np.abs(d[:, i]) < 1e-12
            ok &= ~(par & (np.abs(la[:, i]) > hh[i]))
            safe = np.where(par, 1.0, d[:, i])
            u0 = (-hh[i] - la[:, i]) / safe
            u1 = (hh[i] - la[:, i]) / safe
            lo_, hi_ = np.minimum(u0, u1), np.maximum(u0, u1)
            t0 = np.where(par, t0, np.maximum(t0, lo_))
            t1 = np.where(par, t1, np.minimum(t1, hi_))
        hit |= ok & (t0 <= t1)
    return hit
 
 
class Scene:
    """True geometry from gt_*.npz, plus reference occupancy grids (wall present / removed)."""
 
    def __init__(self, gt_path, removed_name, res):
        d = np.load(gt_path, allow_pickle=False)
        self.names = [str(n) for n in d["names"]]
        self.C, self.R, self.H = (d[k].astype(float) for k in ("centers", "Rs", "halves"))
        top = self.C[:, 2] + np.einsum("bj,bj->b", np.abs(self.R[:, 2, :]), self.H)
        self.floor_idx = np.where(top < FLOOR_TOP_MAX)[0]
        if len(self.floor_idx) == 0:
            raise SystemExit("No floor box found in the ground truth.")
        self.floor_top = float(top[self.floor_idx].max())
        walls = np.where(top >= FLOOR_TOP_MAX)[0]
        rem = np.array([self.names[i] == removed_name for i in range(len(self.names))])
        self.removed_idx = np.array([i for i in walls if rem[i]], int)
        self.wall_final = np.array([i for i in walls if not rem[i]], int)   # walls after removal
        self.wall_all = walls                                              # walls before removal
        if len(self.removed_idx) == 0:
            print(f"warning: no box named '{removed_name}' in the ground truth")
        self.res = res
 
        ext = [np.abs(self.R[i][:2, :]) @ self.H[i] for i in self.floor_idx]
        margin = 0.5
        self.lo = np.min([self.C[i, :2] - e for i, e in zip(self.floor_idx, ext)], axis=0) - margin
        hi = np.max([self.C[i, :2] + e for i, e in zip(self.floor_idx, ext)], axis=0) + margin
        self.nx, self.ny = np.ceil((hi - self.lo) / res).astype(int)
        xs = self.lo[0] + (np.arange(self.nx) + 0.5) * res
        ys = self.lo[1] + (np.arange(self.ny) + 0.5) * res
        X, Y = np.meshgrid(xs, ys)
        cells = np.column_stack([X.ravel(), Y.ravel()])
        on_floor = np.zeros(len(cells), bool)
        for i in self.floor_idx:
            pts = np.column_stack([cells, np.full(len(cells), self.C[i, 2])])
            on_floor |= inside_boxes(pts, self.C[[i]], self.R[[i]], self.H[[i]])
        z = np.full(len(cells), self.floor_top + TEST_H)
        P3 = np.column_stack([cells, z])
 
        def free_mask(idx):
            occ = inside_boxes(P3, self.C[idx], self.R[idx], self.H[idx]) if len(idx) else 0
            return (on_floor & ~occ).reshape(self.ny, self.nx)
 
        self.edt = {
            "removed": distance_transform_edt(free_mask(self.wall_final), sampling=res),
            "present": distance_transform_edt(free_mask(self.wall_all), sampling=res),
        }
        self.free_removed = self.edt["removed"] > 0
 
    # -- reference shortest path on the true geometry -------------------------
    def _cell(self, p):
        return (int((p[1] - self.lo[1]) // self.res), int((p[0] - self.lo[0]) // self.res))
 
    def _snap(self, passable, p, radius=1.0):
        iy, ix = self._cell(p)
        r = int(np.ceil(radius / self.res))
        y0, y1 = max(iy - r, 0), min(iy + r + 1, self.ny)
        x0, x1 = max(ix - r, 0), min(ix + r + 1, self.nx)
        sub = np.argwhere(passable[y0:y1, x0:x1])
        if len(sub) == 0:
            return None
        sub = sub + [y0, x0]
        pts = np.column_stack([self.lo[0] + (sub[:, 1] + 0.5) * self.res,
                               self.lo[1] + (sub[:, 0] + 0.5) * self.res])
        k = int(np.argmin(np.linalg.norm(pts - p, axis=1)))
        return tuple(sub[k]), float(np.linalg.norm(pts[k] - p))
 
    def _los(self, passable, p, q):
        n = max(2, int(np.ceil(np.linalg.norm(q - p) / (self.res * 0.5))))
        pts = p + np.linspace(0, 1, n)[:, None] * (q - p)
        ix = ((pts[:, 0] - self.lo[0]) / self.res).astype(int)
        iy = ((pts[:, 1] - self.lo[1]) / self.res).astype(int)
        ok = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        return bool(ok.all() and passable[iy[ok], ix[ok]].all())
 
    def reference_length(self, which, r_infl, start, end):
        """Shortest path on the true geometry; returns (length, polyline) or (None, None)."""
        passable = self.edt[which] >= max(r_infl, self.res * 0.5)
        s = self._snap(passable, np.asarray(start))
        e = self._snap(passable, np.asarray(end))
        if s is None or e is None:
            return None, None
        ids = np.full(passable.shape, -1, np.int64)
        ids[passable] = np.arange(int(passable.sum()))
        rows, cols, wts = [], [], []
        for dy, dx in ((0, 1), (1, 0), (1, 1), (1, -1)):
            y0, y1 = 0, self.ny - dy
            x0, x1 = (0, self.nx - dx) if dx >= 0 else (-dx, self.nx)
            a = ids[y0:y1, x0:x1]
            b = ids[y0 + dy:y1 + dy, x0 + dx:x1 + dx]
            m = (a >= 0) & (b >= 0)
            rows.append(a[m]); cols.append(b[m])
            wts.append(np.full(int(m.sum()), self.res * np.hypot(dy, dx)))
        n = int(passable.sum())
        g = csr_matrix((np.concatenate(wts), (np.concatenate(rows), np.concatenate(cols))), shape=(n, n))
        si, ei = ids[s[0]], ids[e[0]]
        dist, pred = dijkstra(g, directed=False, indices=si, return_predecessors=True)
        if not np.isfinite(dist[ei]):
            return None, None
        flat = np.argwhere(passable)               # same order as ids assignment (row-major)
        path = [ei]
        while path[-1] != si:
            path.append(pred[path[-1]])
        path = path[::-1]
        xy = np.column_stack([self.lo[0] + (flat[path][:, 1] + 0.5) * self.res,
                              self.lo[1] + (flat[path][:, 0] + 0.5) * self.res])
        xy[0], xy[-1] = np.asarray(start), np.asarray(end)
        out, i = [xy[0]], 0
        while i < len(xy) - 1:                     # line-of-sight shortcuts (removes grid zig-zag)
            j = len(xy) - 1
            while j > i + 1 and not self._los(passable, xy[i], xy[j]):
                j -= 1
            out.append(xy[j]); i = j
        out = np.array(out)
        return float(np.linalg.norm(np.diff(out, axis=0), axis=1).sum()), out
 
 
# ------------------------------ mission -------------------------------------
def load_mission(path):
    """Return (waypoints [N,2] local frame or None, disappear_after or None)."""
    try:
        import yaml
        cfg = yaml.safe_load(Path(path).read_text())
    except Exception as e:   # noqa: BLE001
        print(f"warning: cannot read mission file {path}: {e}")
        return None, None
    found = {}
 
    def walk(d):
        if not isinstance(d, dict):
            return
        for k, v in d.items():
            if k == "ros__parameters" and isinstance(v, dict):
                found.update({kk: vv for kk, vv in v.items() if kk in ("waypoints", "disappear_after")})
            else:
                walk(v)
    walk(cfg)
    w = found.get("waypoints")
    w = np.asarray(w, float).reshape(-1, 2) if w is not None and len(w) else None
    return w, found.get("disappear_after")
 
 
def pick_start_end(spawn):
    wps, after = load_mission(MISSION_FILE) if MISSION_FILE.exists() else (None, None)
    spawn = np.asarray(spawn, float)
    start = np.asarray(START, float) if START is not None else spawn
    if END is not None:
        return start, np.asarray(END, float), "end given in configuration"
    if wps is None:
        raise SystemExit("No mission waypoints found; set END in the configuration.")
    if END_INDEX is not None:
        k = END_INDEX
        return start, spawn + wps[k], f"waypoint {k} (END_INDEX)"
    pts = np.vstack([[0.0, 0.0], wps])             # local origin = spawn
    k = len(pts) - 1
    for i in range(1, len(pts) - 1):               # first point where the route doubles back
        if np.linalg.norm(pts[i + 1] - pts[i - 1]) <= 0.05:
            k = i
            break
    info = f"turning waypoint (list index {k - 1}), disappear_after={after}"
    return start, spawn + pts[k], info
 
 
# ------------------------------ run files -----------------------------------
def find_prefix(run):
    for pre in ("map_final", "map"):
        if (run / f"{pre}_layer0_nodes.csv").exists():
            return pre
    return None
 
 
def read_params(run):
    out = {}
    f = run / "params.txt"
    if f.exists():
        for line in f.read_text().splitlines():
            if ":" in line:
                k, v = line.split(":", 1)
                out[k.strip()] = v.strip()
    return out
 
 
def rviz_node_colors(traversable, contour, normals, edges):
    boundary = traversable & contour
    if len(edges):
        diff = traversable[edges[:, 0]] != traversable[edges[:, 1]]
        boundary[edges[diff].ravel()] = True

    colors = np.tile((0.0, 0.0, 1.0), (len(traversable), 1))
    colors[np.linalg.norm(normals, axis=1) <= 1e-8] = (0.6, 0.6, 0.6)
    colors[~traversable] = (1.0, 0.0, 0.0)
    colors[boundary] = (0.0, 1.0, 0.0)
    return colors


def load_map(run):
    pre = find_prefix(run)
    if pre is None:
        return None
    d = np.atleast_1d(np.genfromtxt(run / f"{pre}_layer0_nodes.csv", delimiter=",", names=True))
    if d.size == 0 or "x" not in d.dtype.names:
        return None
    ids = d["id"].astype(np.int64)
    ef = run / f"{pre}_layer0_edges.csv"
    e = np.atleast_1d(np.genfromtxt(ef, delimiter=",", names=True, dtype=np.int64)) if ef.exists() else np.array([])
    edges = np.zeros((0, 2), np.int64)
    if e.size and e.dtype.names:
        order = np.argsort(ids)
        sid = ids[order]
        ea = np.searchsorted(sid, e["a"])
        eb = np.searchsorted(sid, e["b"])
        ok = (ea < len(sid)) & (eb < len(sid))
        ok[ok] &= (sid[ea[ok]] == e["a"][ok]) & (sid[eb[ok]] == e["b"][ok])
        edges = np.column_stack([order[ea[ok]], order[eb[ok]]])
    fields = d.dtype.names or ()
    traversable = d["traversable"] > 0.5
    contour = d["contour"] > 0.5 if "contour" in fields else np.zeros(len(d), bool)
    normal_fields = ("nx", "ny", "nz")
    normals = (np.column_stack([d[k] for k in normal_fields])
               if all(k in fields for k in normal_fields) else np.zeros((len(d), 3)))
    return {
        "xyz": np.column_stack([d["x"], d["y"], d["z"]]),
        "trav": traversable,
        "edges": edges,
        "colors": rviz_node_colors(traversable, contour, normals, edges),
    }
 
 
# ------------------------------ evaluation ----------------------------------
def evaluate_run(run, scene, start, end, robot_radius, refs, out_dir):
    m = load_map(run)
    if m is None:
        return []
    xyz, trav, edges = m["xyz"], m["trav"], m["edges"]
    zrel = xyz[:, 2] - scene.floor_top
    floor_plane = zrel <= FLOOR_NODE_Z_MAX
    p = read_params(run)
    algo = p.get("algorithm", "")
    free = p.get("free_area_enabled", "")
    free = {"1": "free", "true": "free", "0": "nofree", "false": "nofree"}.get(free.lower(), free or "?")
    # nodes left on/in the removed wall (floor nodes under it, z ~ floor, are not counted)
    in_removed = int((inside_boxes(xyz, scene.C[scene.removed_idx], scene.R[scene.removed_idx],
                                   scene.H[scene.removed_idx], tol=0.05) & (zrel > 0.05)).sum()
                     ) if len(scene.removed_idx) else None
 
    P3 = xyz.copy()
    P3[:, 2] = scene.floor_top + TEST_H
    wf = scene.wall_final
    sd_wall = (signed_dist_to_boxes(P3, scene.C[wf], scene.R[wf], scene.H[wf])
               if len(wf) else np.full(len(xyz), np.inf))
    untrav_tree = cKDTree(xyz[~trav, :2]) if (~trav).any() else None
 
    rows = []
    for ci, cl in enumerate(CLEARANCES):
        r_infl = robot_radius + cl
        map_clearance = MAP_NODE_CLEARANCE + cl
        valid = floor_plane & (trav | IGNORE_TRAVERSABLE)
        if MODE in ("gt", "both"):
            valid &= sd_wall >= r_infl
        if MODE in ("map", "both") and untrav_tree is not None:
            cand = np.where(valid)[0]
            dd, _ = untrav_tree.query(xyz[cand, :2], k=1)
            valid[cand[dd < map_clearance]] = False
 
        row = {
            "run": run.name, "algorithm": algo, "free_area": free, "clearance": cl,
            "r_infl": r_infl, "map_clearance": map_clearance,
            "nodes": int(len(xyz)), "valid_nodes": int(valid.sum()),
            "valid_pct": 100.0 * valid.sum() / len(xyz), "nodes_in_removed_box": in_removed,
            "straight_dist": float(np.linalg.norm(end - start)),
        }
        ref_rem, ref_pre = refs[ci]
        row["ref_len_wall_removed"] = ref_rem[0]
        row["ref_len_wall_present"] = ref_pre[0]
 
        # edges between valid nodes that stay clear of the true walls
        e = edges[valid[edges[:, 0]] & valid[edges[:, 1]]] if len(edges) else edges
        if len(e) and MODE in ("gt", "both") and len(wf):
            bad = segments_hit_boxes(P3[e[:, 0]], P3[e[:, 1]], scene.C[wf], scene.R[wf], scene.H[wf], r_infl)
            e = e[~bad]
        row["edges_used"] = int(len(e))
 
        path_xy, path_xyz, status = None, None, "ok"
        connected = np.zeros(len(xyz), dtype=bool)
        if len(e):
            connected[np.unique(e)] = True
        vidx = np.where(valid & connected)[0]
        if len(vidx) == 0 or len(e) == 0:
            status = "no valid graph"
        else:
            tree = cKDTree(xyz[vidx, :2])
            search_start = start + np.asarray(START_SEARCH_OFFSET, float)
            search_ds, js = tree.query(search_start)
            de, je = tree.query(end)
            s, t = int(vidx[js]), int(vidx[je])
            ds = float(np.linalg.norm(xyz[s, :2] - start))
            row["snap_start"], row["snap_end"] = ds, float(de)
            if search_ds > START_SNAP_RADIUS or de > END_SNAP_RADIUS:
                status = "no connected node near start/end"
            else:
                w = np.linalg.norm(xyz[e[:, 0], :2] - xyz[e[:, 1], :2], axis=1)
                n = len(xyz)
                g = csr_matrix((w, (e[:, 0], e[:, 1])), shape=(n, n))
                dist, pred = dijkstra(g, directed=False, indices=s, return_predecessors=True)
                if not np.isfinite(dist[t]):
                    status = "start and end disconnected"
                else:
                    path = [t]
                    while path[-1] != s:
                        path.append(int(pred[path[-1]]))
                    path = path[::-1]
                    path_xy = xyz[path, :2]
                    path_xyz = xyz[path]
                    row["graph_len"] = float(dist[t])
                    row["total_len"] = float(dist[t] + ds + de)
                    row["path_nodes"] = len(path)
                    if ref_rem[0]:
                        row["ratio_vs_removed"] = row["total_len"] / ref_rem[0]
        row["status"] = status
        rows.append(row)
        if PLOT and ci == 0:
            plot_run(out_dir / f"{run.name}_path.png", scene, xyz, valid, path_xy, start, end,
                     f"{run.name}  r_infl={r_infl:g}  {status}", ref_rem[1])
        if OPEN3D and ci == 0:
            visualize_open3d(
                xyz, m["colors"], edges, path_xyz, start, end, scene.floor_top,
                ref_rem[1], f"{run.name}  r_infl={r_infl:g}  {status}",
            )
    return rows
 
 
def plot_run(path, scene, xyz, valid, path_xy, start, end, title, ref_poly):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(8, 8))
    ext = [scene.lo[0], scene.lo[0] + scene.nx * scene.res, scene.lo[1], scene.lo[1] + scene.ny * scene.res]
    ax.imshow(~scene.free_removed, origin="lower", extent=ext, cmap="Greys", alpha=0.35)
    ax.scatter(xyz[~valid, 0], xyz[~valid, 1], s=2, c="0.7", label="excluded nodes")
    ax.scatter(xyz[valid, 0], xyz[valid, 1], s=3, c="tab:blue", label="valid nodes")
    if ref_poly is not None:
        ax.plot(ref_poly[:, 0], ref_poly[:, 1], "g--", lw=1.5, label="reference (wall removed)")
    if path_xy is not None:
        ax.plot(path_xy[:, 0], path_xy[:, 1], "r-", lw=2, label="graph path")
    ax.plot(*start, "go", ms=9, label="start")
    ax.plot(*end, "m*", ms=13, label="end")
    ax.set_aspect("equal")
    ax.legend(fontsize=7, loc="upper right")
    ax.set_title(title, fontsize=8)
    fig.savefig(path, dpi=110, bbox_inches="tight")
    plt.close(fig)
 
 
def visualize_open3d(xyz, node_colors, edges, path_xyz, start, end,
                     floor_z, ref_poly, title):
    import open3d as o3d
    from open3d.visualization import rendering

    geoms = []
    nodes = o3d.geometry.PointCloud()
    nodes.points = o3d.utility.Vector3dVector(xyz)
    nodes.colors = o3d.utility.Vector3dVector(node_colors)
    node_material = rendering.MaterialRecord()
    node_material.shader = "defaultUnlit"
    node_material.point_size = 5.0
    geoms.append({"name": "map_nodes", "geometry": nodes, "material": node_material})

    if len(edges):
        graph = o3d.geometry.LineSet()
        graph.points = o3d.utility.Vector3dVector(xyz)
        graph.lines = o3d.utility.Vector2iVector(edges.astype(np.int32))
        edge_colors = (node_colors[edges[:, 0]] + node_colors[edges[:, 1]]) * 0.5
        graph.colors = o3d.utility.Vector3dVector(edge_colors)
        edge_material = rendering.MaterialRecord()
        edge_material.shader = "unlitLine"
        edge_material.line_width = 1.5
        geoms.append({"name": "map_edges", "geometry": graph, "material": edge_material})

    path_z = floor_z + 0.04
    if path_xyz is not None and len(path_xyz) > 1:
        path = o3d.geometry.LineSet()
        path.points = o3d.utility.Vector3dVector(path_xyz + (0.0, 0.0, 0.04))
        path.lines = o3d.utility.Vector2iVector(
            np.column_stack((np.arange(len(path_xyz) - 1), np.arange(1, len(path_xyz))))
        )
        path.paint_uniform_color((1.0, 0.25, 0.0))
        path_material = rendering.MaterialRecord()
        path_material.shader = "unlitLine"
        path_material.line_width = 5.0
        geoms.append({"name": "computed_path", "geometry": path, "material": path_material})

    if ref_poly is not None and len(ref_poly) > 1:
        reference = o3d.geometry.LineSet()
        ref_xyz = np.column_stack((ref_poly, np.full(len(ref_poly), path_z + 0.02)))
        reference.points = o3d.utility.Vector3dVector(ref_xyz)
        reference.lines = o3d.utility.Vector2iVector(
            np.column_stack((np.arange(len(ref_xyz) - 1), np.arange(1, len(ref_xyz))))
        )
        reference.paint_uniform_color((0.0, 0.8, 1.0))
        reference_material = rendering.MaterialRecord()
        reference_material.shader = "unlitLine"
        reference_material.line_width = 2.0
        geoms.append({"name": "reference_path", "geometry": reference,
                      "material": reference_material})

    marker_radius = max(float(np.ptp(xyz, axis=0).max()) * 0.008, 0.03)
    marker_material = rendering.MaterialRecord()
    marker_material.shader = "defaultLit"
    for name, point, color in (
        ("start_marker", start, (1.0, 1.0, 0.0)),
        ("end_marker", end, (0.0, 1.0, 1.0)),
    ):
        marker = o3d.geometry.TriangleMesh.create_sphere(radius=marker_radius)
        marker.compute_vertex_normals()
        marker.translate((point[0], point[1], path_z))
        marker.paint_uniform_color(color)
        geoms.append({"name": name, "geometry": marker, "material": marker_material})

    centre = (xyz.min(axis=0) + xyz.max(axis=0)) / 2.0
    span = max(float(np.ptp(xyz, axis=0).max()), marker_radius * 10)
    eye = centre + np.array((0.0, -0.8 * span, 0.9 * span))
    o3d.visualization.draw(
        geoms, title=title, width=1400, height=900,
        bg_color=(0.0, 0.0, 0.0, 1.0), lookat=centre, eye=eye,
        up=(0.0, 0.0, 1.0), show_skybox=False,
    )


# ------------------------------ main ----------------------------------------
def main():
    robot_radius = (0.5 * float(np.hypot(*ROBOT_SIZE))
                    if ROBOT_SIZE is not None else ROBOT_RADIUS)
    out_dir = OUT_DIR or (RUN_ROOT / "eval_path")
    out_dir.mkdir(parents=True, exist_ok=True)
 
    scene = Scene(GT_PATH, REMOVED_BOX, REF_RES)
    start, end, how = pick_start_end(SPAWN_XY)
    print(f"start={np.round(start, 3).tolist()}  end={np.round(end, 3).tolist()}  ({how})")
    print(f"robot radius={robot_radius:.3f} m, clearances={CLEARANCES}, mode={MODE}")
 
    refs = []
    for cl in CLEARANCES:
        r_infl = robot_radius + cl
        refs.append((scene.reference_length("removed", r_infl, start, end),
                     scene.reference_length("present", r_infl, start, end)))
        a, b = refs[-1][0][0], refs[-1][1][0]
        print(f"  r_infl={r_infl:.3f}: reference length wall removed="
              f"{'-' if a is None else f'{a:.2f}'} m, wall present={'-' if b is None else f'{b:.2f}'} m")
        if a is not None and b is not None and abs(a - b) < 0.05:
            print("  note: removing the wall does not change the optimal path for this start/end, "
                  "so path length cannot show adaptation here.")
 
    matching_runs = sorted(p for p in RUN_ROOT.glob(RUN_GLOB) if p.is_dir())
    runs = matching_runs
    if RUN_NAME is not None:
        runs = [p for p in matching_runs if p.name == RUN_NAME]
        if not runs:
            raise SystemExit(
                f"Run folder {RUN_NAME!r} not found among {RUN_ROOT}/{RUN_GLOB}"
            )
    if not runs:
        raise SystemExit(f"No run folders match {RUN_ROOT}/{RUN_GLOB}")
    rows = []
    for run in runs:
        got = evaluate_run(run, scene, start, end, robot_radius, refs, out_dir)
        if not got:
            print(f"skip {run.name}: no layer0 node csv")
        rows += got
 
    f = lambda v, w, d=2: f"{v:{w}.{d}f}" if isinstance(v, (int, float)) and v is not None else f"{'-':>{w}}"
    print(f"\n{'algo':>6} {'free':>7} {'clr':>5} {'valid%':>7} {'in_box':>6} {'graph':>7} {'total':>7} "
          f"{'ref_rm':>7} {'ratio':>6}  status   [run]")
    for r in rows:
        print(f"{r['algorithm']:>6} {r['free_area']:>7} {f(r['clearance'], 5)} {f(r['valid_pct'], 7, 1)} "
              f"{str(r['nodes_in_removed_box']):>6} {f(r.get('graph_len'), 7)} {f(r.get('total_len'), 7)} "
              f"{f(r['ref_len_wall_removed'], 7)} {f(r.get('ratio_vs_removed'), 6)}  {r['status']}   [{r['run']}]")
 
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with (out_dir / "summary.csv").open("w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    (out_dir / "summary.json").write_text(json.dumps(
        {"start": start.tolist(), "end": end.tolist(), "robot_radius": robot_radius,
         "clearances": CLEARANCES, "mode": MODE, "runs": rows}, indent=2, default=str))
    print(f"\nWrote {out_dir}/summary.csv, summary.json" + (", per-run *_path.png" if PLOT else ""))
 
 
if __name__ == "__main__":
    main()