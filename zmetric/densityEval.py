#!/usr/bin/env python3
"""
Contour / traversability / timing evaluation of saved mapper runs (layer 0 = fine layer).
 
For every run folder (map_final_layer0_nodes.csv or map_layer0_nodes.csv, metrics.csv, params.txt):
  1. Contour nodes in the INNER floor area (floor minus padding around wall footprints,
     floor perimeter and, optionally, the edge of the sensed region). Contour there is spurious.
  2. (optional) Traversable nodes that sit on / inside wall geometry.
  3. Average processing time per frame (metrics.csv, total_ms).
 
    python eval_contour.py
    python eval_contour.py --root /path/to/runs --glob "long_room_grid_s*" --pad 0.5
"""
import argparse
import csv
import json
import re
from pathlib import Path
 
import numpy as np
from scipy.ndimage import distance_transform_edt
 
# ============================ CONFIG (edit here) ============================
RUN_ROOT = Path("/home/faza/topoMapWs/zused/1")
RUN_GLOB = "long_room_grid_s*"
GT_PATH = Path("/home/faza/topoMapWs/src/scenarios/groundTruths/gt_long.npz")
OUT_DIR = None                 # None -> RUN_ROOT / "eval_contour"
 
INNER_PAD = 0.5                 # [m] main padding: contour closer than this to an edge is not counted
PAD_SWEEP = [0.25, 0.5, 0.75, 1.0]   # extra paddings reported in summary.csv
GRID_RES = 0.05                # [m] resolution of the floor mask
FLOOR_TOP_MAX = 0.05           # a box whose highest point is below this is "floor"
FLOOR_NODE_Z_MAX = 0.25        # node counts as floor node if z - floor_top <= this
OBSTACLE_TEST_H = 0.3          # height above the floor used to test wall footprints
 
# Sensed region = within radius of the robot path (no occlusion). Set to None to ignore.
# ASSUMPTION: long_room mission = one waypoint 10 m ahead of the spawn (1.5, 0). Edit if different.
OBSERVED = {"trajectory": [(1.5, 0.0), (11.5, 0.0)], "radius": 15.0, "sensor_height": 0.5}
 
CHECK_WALLS = True             # optional check 2
WALL_Z_MIN = 0.3               # [m above floor] nodes below this near a wall are floor/base, not wall
WALL_TOL = 0.15                # [m] distance to a wall surface to count as "on the wall"
WARMUP_FRAMES = 0              # frames skipped for the timing average
SAVE_DETAILS = True            # per-run csv with inner contour nodes
PLOT = True                    # per-run top-down png
# ============================================================================
 
 
# ------------------------------ geometry ------------------------------------
def inside_boxes(p, C, R, H, tol=0.0):
    hit = np.zeros(len(p), bool)
    for c, r, h in zip(C, R, H):
        hit |= (np.abs((p - c) @ r) <= h + tol).all(axis=1)
    return hit
 
 
def dist_to_boxes(p, C, R, H):
    best = np.full(len(p), np.inf)
    for c, r, h in zip(C, R, H):
        q = np.abs((p - c) @ r) - h
        outside = np.linalg.norm(np.maximum(q, 0.0), axis=1)
        inside = np.minimum(q.max(axis=1), 0.0)
        best = np.minimum(best, np.abs(outside + inside))
    return best
 
 
def segment_dist(P, traj):
    d = np.full(len(P), np.inf)
    pts = np.asarray(traj, float)
    segs = list(zip(pts[:-1], pts[1:])) if len(pts) > 1 else [(pts[0], pts[0])]
    for a, b in segs:
        ab = b - a
        den = float(ab @ ab)
        t = np.clip(((P - a) @ ab) / den, 0, 1) if den > 0 else np.zeros(len(P))
        d = np.minimum(d, np.linalg.norm(P - (a + t[:, None] * ab), axis=1))
    return d
 
 
class Geometry:
    def __init__(self, gt_path, res, use_observed):
        d = np.load(gt_path, allow_pickle=False)
        self.names = [str(n) for n in d["names"]]
        self.C, self.R, self.H = (d[k].astype(float) for k in ("centers", "Rs", "halves"))
        top = self.C[:, 2] + np.einsum("bj,bj->b", np.abs(self.R[:, 2, :]), self.H)
        self.floor_idx = np.where(top < FLOOR_TOP_MAX)[0]
        self.wall_idx = np.where(top >= FLOOR_TOP_MAX)[0]
        if len(self.floor_idx) == 0:
            raise SystemExit("No floor box found (no box with top z < FLOOR_TOP_MAX).")
        self.floor_top = float(top[self.floor_idx].max())
        self.res = res
 
        ext = [np.abs(self.R[i][:2, :]) @ self.H[i] for i in self.floor_idx]
        self.lo = np.min([self.C[i, :2] - e for i, e in zip(self.floor_idx, ext)], axis=0)
        hi = np.max([self.C[i, :2] + e for i, e in zip(self.floor_idx, ext)], axis=0)
        self.nx, self.ny = np.ceil((hi - self.lo) / res).astype(int)
        xs = self.lo[0] + (np.arange(self.nx) + 0.5) * res
        ys = self.lo[1] + (np.arange(self.ny) + 0.5) * res
        X, Y = np.meshgrid(xs, ys)
        cells = np.column_stack([X.ravel(), Y.ravel()])
 
        on_floor = np.zeros(len(cells), bool)
        for i in self.floor_idx:
            pts = np.column_stack([cells, np.full(len(cells), self.C[i, 2])])
            on_floor |= inside_boxes(pts, self.C[[i]], self.R[[i]], self.H[[i]])
        blocked = np.zeros(len(cells), bool)
        if len(self.wall_idx):
            z = np.full(len(cells), self.floor_top + OBSTACLE_TEST_H)
            blocked = inside_boxes(np.column_stack([cells, z]), self.C[self.wall_idx],
                                   self.R[self.wall_idx], self.H[self.wall_idx])
        valid = on_floor & ~blocked
        if use_observed and OBSERVED:
            rxy = np.sqrt(max(OBSERVED["radius"] ** 2 - OBSERVED["sensor_height"] ** 2, 0.0))
            valid &= segment_dist(cells, OBSERVED["trajectory"]) <= rxy
        self.valid = valid.reshape(self.ny, self.nx)
        # metres from each valid cell to the nearest non-valid cell (wall, floor edge, unsensed)
        self.edge_dist = distance_transform_edt(self.valid, sampling=res)
 
    def lookup_edge_dist(self, xy):
        ix = np.floor((xy[:, 0] - self.lo[0]) / self.res).astype(int)
        iy = np.floor((xy[:, 1] - self.lo[1]) / self.res).astype(int)
        ok = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        out = np.zeros(len(xy))
        out[ok] = self.edge_dist[iy[ok], ix[ok]]
        return out
 
 
# ------------------------------ run files -----------------------------------
def find_nodes_file(run):
    for name in ("map_final_layer0_nodes.csv", "map_layer0_nodes.csv"):
        if (run / name).exists():
            return run / name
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
 
 
def spacing_from_name(name):
    m = re.search(r"_s(\d+(?:p\d+)?)_", name)
    return float(m.group(1).replace("p", ".")) if m else None
 
 
def read_timing(run):
    f = run / "metrics.csv"
    if not f.exists():
        return {}
    with f.open() as fh:
        rows = list(csv.DictReader(fh))
    if not rows:
        return {}
    ms = np.array([float(r["total_ms"]) for r in rows])[WARMUP_FRAMES:]
    pts = np.array([float(r["points"]) for r in rows])
    return {
        "frames": len(rows),
        "avg_ms_per_frame": float(ms.mean()) if len(ms) else None,
        "median_ms": float(np.median(ms)) if len(ms) else None,
        "p95_ms": float(np.percentile(ms, 95)) if len(ms) else None,
        "max_ms": float(ms.max()) if len(ms) else None,
        "avg_points_per_frame": float(pts.mean()),
        "dropped_frames": int(float(rows[-1].get("dropped_total", 0))),
    }
 
 
def pct(a, b):
    return float(100.0 * a / b) if b else None
 
 
# ------------------------------ evaluation ----------------------------------
def evaluate_run(run, geo, pads, out_dir):
    nf = find_nodes_file(run)
    if nf is None:
        return None
    d = np.atleast_1d(np.genfromtxt(nf, delimiter=",", names=True))
    if d.size == 0 or "x" not in d.dtype.names:
        return None
    xyz = np.column_stack([d["x"], d["y"], d["z"]])
    trav = d["traversable"] > 0.5
    cont = d["contour"] > 0.5
    zrel = xyz[:, 2] - geo.floor_top
    edge_d = geo.lookup_edge_dist(xyz[:, :2])
    floor_plane = zrel <= FLOOR_NODE_Z_MAX
 
    params = read_params(run)
    algo = params.get("algorithm", "")
    vig = params.get("base_vigilance" if algo == "mlatc" else "vigilance")
    vig = float(vig) if vig else None
    s = spacing_from_name(run.name)
 
    r = {
        "run": run.name, "grid_spacing": s, "vigilance": vig,
        "s_over_vig": (s / vig) if (s and vig) else None,
        "algorithm": algo, "alpha": params.get("alpha"), "lambda": params.get("lambda_points"),
        "nodes": int(len(d)), "floor_nodes": int(floor_plane.sum()),
        "contour_total": int(cont.sum()),
        "contour_on_floor_plane": int((cont & floor_plane).sum()),
    }
 
    for pad in pads:
        inner = floor_plane & (edge_d > pad)
        band = floor_plane & ~inner
        t = f"p{pad:.2f}".replace(".", "p")
        r[f"inner_nodes_{t}"] = int(inner.sum())
        r[f"inner_contour_{t}"] = int((inner & cont).sum())
        r[f"inner_contour_pct_{t}"] = pct((inner & cont).sum(), inner.sum())
        r[f"inner_contour_trav_{t}"] = int((inner & cont & trav).sum())
        r[f"inner_untrav_{t}"] = int((inner & ~trav).sum())
        r[f"inner_untrav_pct_{t}"] = pct((inner & ~trav).sum(), inner.sum())
        r[f"band_nodes_{t}"] = int(band.sum())
        r[f"band_contour_{t}"] = int((band & cont).sum())
 
    if CHECK_WALLS and len(geo.wall_idx):
        C, R, H = geo.C[geo.wall_idx], geo.R[geo.wall_idx], geo.H[geo.wall_idx]
        dw = dist_to_boxes(xyz, C, R, H)
        inside = inside_boxes(xyz, C, R, H, tol=-0.02)
        on_wall = (zrel >= WALL_Z_MIN) & ((dw <= WALL_TOL) | inside)
        r["wall_nodes"] = int(on_wall.sum())
        r["wall_traversable"] = int((on_wall & trav).sum())
        r["wall_traversable_pct"] = pct((on_wall & trav).sum(), on_wall.sum())
        r["traversable_inside_wall_volume"] = int((trav & inside).sum())
 
    r.update(read_timing(run))
 
    tag = f"p{INNER_PAD:.2f}".replace(".", "p")
    inner = floor_plane & (edge_d > INNER_PAD)
    if SAVE_DETAILS:
        sel = inner & cont
        with (out_dir / f"{run.name}_inner_contour.csv").open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["x", "y", "z", "traversable", "edge_dist_m"])
            for i in np.where(sel)[0]:
                w.writerow([*xyz[i].tolist(), int(trav[i]), float(edge_d[i])])
    if PLOT:
        plot_run(
            out_dir / f"{run.name}.png", geo, xyz, cont, floor_plane, edge_d, INNER_PAD, run.name)
    r["_primary_tag"] = tag
    return r
 
 
def plot_run(path, geo, xyz, cont, floor_plane, edge_d, pad, title):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(11, 6))
    ext = [geo.lo[0], geo.lo[0] + geo.nx * geo.res, geo.lo[1], geo.lo[1] + geo.ny * geo.res]
    ax.imshow(geo.edge_dist > pad, origin="lower", extent=ext, cmap="Greys", alpha=0.2)
    inner = floor_plane & (edge_d > pad)
    x, y = xyz[:, 0], xyz[:, 1]
    ax.scatter(x[~cont], y[~cont], s=1, c="0.55", label="non-contour")
    ax.scatter(x[cont & ~inner], y[cont & ~inner], s=6, c="orange", label="contour (edge band / walls)")
    ax.scatter(x[cont & inner], y[cont & inner], s=12, c="red", label=f"contour INNER (pad {pad:g} m)")
    ax.set_xlim(x.min() - 1, x.max() + 1)
    ax.set_ylim(y.min() - 1, y.max() + 1)
    ax.set_aspect("equal")
    ax.legend(loc="upper right", markerscale=3, fontsize=8)
    ax.set_title(title, fontsize=9)
    fig.savefig(path, dpi=110, bbox_inches="tight")
    plt.close(fig)
 
 
# ------------------------------ main ----------------------------------------
def main():
    global INNER_PAD, PLOT

    ap = argparse.ArgumentParser()
    ap.add_argument("--root", type=Path, default=RUN_ROOT)
    ap.add_argument("--glob", default=RUN_GLOB)
    ap.add_argument("--gt", type=Path, default=GT_PATH)
    ap.add_argument("--out", type=Path, default=OUT_DIR)
    ap.add_argument("--pad", type=float, default=INNER_PAD)
    ap.add_argument("--no-observed", action="store_true", help="ignore sensed-region edge")
    ap.add_argument("--no-plot", action="store_true")
    a = ap.parse_args()
 
    INNER_PAD = a.pad
    PLOT = PLOT and not a.no_plot
    out_dir = a.out or (a.root / "eval_contour")
    out_dir.mkdir(parents=True, exist_ok=True)
    pads = sorted(set(PAD_SWEEP + [INNER_PAD]))
 
    geo = Geometry(a.gt, GRID_RES, use_observed=not a.no_observed)
    print(f"GT: {len(geo.names)} boxes, floor_top={geo.floor_top:.3f}, "
          f"floor boxes={[geo.names[i] for i in geo.floor_idx]}, "
          f"valid floor area={geo.valid.sum() * GRID_RES ** 2:.1f} m^2, "
          f"observed-region edge={'off' if (a.no_observed or not OBSERVED) else 'on'}")
 
    runs = sorted((p for p in a.root.glob(a.glob) if p.is_dir()),
                  key=lambda p: (spacing_from_name(p.name) or 1e9, p.name))
    if not runs:
        raise SystemExit(f"No run folders match {a.root}/{a.glob}")
 
    rows = []
    for run in runs:
        r = evaluate_run(run, geo, pads, out_dir)
        if r is None:
            print(f"skip {run.name}: no layer0 node csv")
            continue
        rows.append(r)
 
    tag = f"p{INNER_PAD:.2f}".replace(".", "p")
    hdr = (f"{'s[m]':>6} {'s/vig':>6} {'nodes':>7} {'inner':>7} {'inn.cont':>8} {'%':>6} "
           f"{'inn.untrav%':>11} {'wallTrav':>8} {'ms/frame':>9} {'avg pts/frame':>13} {'drop':>5}")
    print(f"\nPadding = {INNER_PAD:g} m\n{hdr}")
    f1 = lambda v, w, p=1: f"{v:{w}.{p}f}" if v is not None else " " * (w - 1) + "-"
    for r in rows:
        print(f"{f1(r['grid_spacing'], 6, 2)} {f1(r['s_over_vig'], 6, 2)} {r['nodes']:>7d} "
              f"{r['inner_nodes_' + tag]:>7d} {r['inner_contour_' + tag]:>8d} "
              f"{f1(r['inner_contour_pct_' + tag], 6, 2)} {f1(r['inner_untrav_pct_' + tag], 11, 2)} "
              f"{r.get('wall_traversable', '-'):>8} {f1(r.get('avg_ms_per_frame'), 9, 2)} "
              f"{f1(r.get('avg_points_per_frame'), 13, 1)} "
              f"{r.get('dropped_frames', '-'):>5}")
 
    for r in rows:
        r.pop("_primary_tag", None)
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with (out_dir / "summary.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    (out_dir / "summary.json").write_text(json.dumps(
        {"settings": {"pad": INNER_PAD, "pads": pads, "grid_res": GRID_RES,
                      "floor_node_z_max": FLOOR_NODE_Z_MAX, "observed": OBSERVED,
                      "wall_z_min": WALL_Z_MIN, "wall_tol": WALL_TOL,
                      "warmup_frames": WARMUP_FRAMES}, "runs": rows}, indent=2))
    print(f"\nWrote {out_dir}/summary.csv, summary.json"
          f"{', per-run png + inner_contour csv' if (PLOT or SAVE_DETAILS) else ''}")
 
 
if __name__ == "__main__":
    main()
 