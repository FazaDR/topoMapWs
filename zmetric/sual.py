#!/usr/bin/env python3
"""3D view of MLATC vigilance when a node is passed up.
 
Layers are stacked along the up axis. For every layer that p reaches, a wireframe
sphere of radius rho * alpha**(layer-1) is drawn around s1 (green) and s2 (teal),
the two nearest nodes of that layer. p keeps being passed up while d1 >= rho; it
stops at the first layer where d1 < rho (p becomes a child of s1 there).
 
Camera: left-drag orbit, wheel zoom, right-drag (or ctrl+left) pan  (Open3D defaults).
Move p:  arrow keys = horizontal, PageUp/PageDown = up axis, Home = reset.
 
  python vigilance_3d.py                       # built-in demo graph
  python vigilance_3d.py --npz mlatc_map.npz   # layers saved by save_mlatc_map()
"""
import argparse
 
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree
 
COLORS = [(0.16, 0.49, 0.88), (0.88, 0.48, 0.12), (0.56, 0.27, 0.68),
          (0.09, 0.63, 0.52), (0.75, 0.22, 0.17), (0.50, 0.50, 0.50)]
GREEN, TEAL, RED, DARK, DIM = (0.12, 0.64, 0.29), (0.0, 0.64, 0.64), (0.88, 0.19, 0.19), \
    (0.1, 0.1, 0.1), (0.75, 0.75, 0.75)
 
 
# ----------------------------------------------------------------- data
def greedy(points, r):
    """Keep a point only if no kept point is within r (same test as d1 >= rho -> new node)."""
    kept = np.empty((len(points), 3))
    n = 0
    for p in points:
        if n == 0 or np.min(np.linalg.norm(kept[:n] - p, axis=1)) >= r:
            kept[n] = p
            n += 1
    return kept[:n].copy()
 
 
def demo_layers(rho, alpha, n_layers, up):
    rng = np.random.default_rng(7)
    walls = [(0, 0, 14, 0), (14, 0, 14, 10), (14, 10, 0, 10), (0, 10, 0, 0), (4, 3, 10, 3), (4, 7, 10, 7)]
    pts = []
    for x0, y0, x1, y1 in walls:
        t = np.linspace(0, 1, int(round(np.hypot(x1 - x0, y1 - y0) / 0.1)) + 1)
        for z in np.arange(0, 2.51, 0.1):
            pts.append(np.stack([x0 + (x1 - x0) * t, y0 + (y1 - y0) * t, np.full_like(t, z)], 1))
    gx, gy = np.meshgrid(np.arange(0, 14.01, 0.25), np.arange(0, 10.01, 0.25))
    pts.append(np.stack([gx.ravel(), gy.ravel(), np.zeros(gx.size)], 1))
    pts = np.concatenate(pts)
    rng.shuffle(pts)
    layers, src = [], pts
    for l in range(n_layers):
        src = greedy(src, rho * alpha ** l)
        layers.append(src)
    if up == "y":
        layers = [p[:, [0, 2, 1]] for p in layers]
    return layers
 
 
def pair_edges(pos, r):
    pairs = sorted(cKDTree(pos).query_pairs(1.8 * r)) if len(pos) > 1 else []
    return np.array(pairs, dtype=np.int32).reshape(-1, 2)
 
 
def npz_layers(path):
    d = np.load(path)
    layers, edges, i = [], [], 0
    while f"layer_{i}_positions" in d:
        slot = {int(n): k for k, n in enumerate(d[f"layer_{i}_node_ids"])}
        e = [(slot[int(a)], slot[int(b)]) for a, b in d[f"layer_{i}_edges"]
             if int(a) in slot and int(b) in slot]
        layers.append(d[f"layer_{i}_positions"].astype(float))
        edges.append(np.array(e, dtype=np.int32).reshape(-1, 2))
        i += 1
    return layers, edges
 
 
def analyse(layers, rhos, p):
    """Walk up from layer 1. Stop at the first layer where d1 < rho."""
    res = []
    for l, (pos, r) in enumerate(zip(layers, rhos)):
        d = np.linalg.norm(pos - p, axis=1)
        o = np.argsort(d)[:2]
        s2 = int(o[1]) if len(o) > 1 else None
        res.append(dict(l=l, r=r, s1=int(o[0]), s2=s2, d1=float(d[o[0]]),
                        d2=None if s2 is None else float(d[s2]), add=bool(d[o[0]] >= r)))
        if not res[-1]["add"]:
            break
    return res
 
 
def summary(res):
    last = res[-1]
    k = last["l"] + 1
    if last["add"]:
        return f"p is outside the vigilance of every layer (top rho = {last['r']:g}): a new layer would be created."
    if last["l"] == 0:
        return f"Layer 1: d1 = {last['d1']:.2f} < rho = {last['r']:g}, p only moves s1. Nothing is passed up."
    return (f"p is a new node in layers 1..{k - 1}; at layer {k} d1 = {last['d1']:.2f} < rho = {last['r']:g}, "
            f"so it becomes a child of s1 (index {last['s1']}).")
 
 
# ------------------------------------------------------------ geometry
def lineset(points, lines, color):
    ls = o3d.geometry.LineSet()
    ls.points = o3d.utility.Vector3dVector(np.asarray(points, dtype=float))
    ls.lines = o3d.utility.Vector2iVector(np.asarray(lines, dtype=np.int32).reshape(-1, 2))
    ls.paint_uniform_color(color)
    return ls
 
 
def wire_sphere(center, r, color, resolution=20):
    mesh = o3d.geometry.TriangleMesh.create_sphere(radius=r, resolution=resolution)
    ls = o3d.geometry.LineSet.create_from_triangle_mesh(mesh)
    ls.translate(np.asarray(center, dtype=float))
    ls.paint_uniform_color(color)
    return ls
 
 
def marker(center, r, color):
    m = o3d.geometry.TriangleMesh.create_sphere(radius=r)
    m.translate(np.asarray(center, dtype=float))
    m.paint_uniform_color(color)
    m.compute_vertex_normals()
    return m
 
 
class App:
    def __init__(self, vis, layers, edges, rhos, up, dz, p, step):
        self.vis, self.layers, self.edges, self.rhos = vis, layers, edges, rhos
        self.up_i = 2 if up == "z" else 1
        self.h = [0, 1] if up == "z" else [0, 2]
        self.dz, self.step = dz, step
        self.p0 = np.array(p, dtype=float)
        self.p = self.p0.copy()
        self.dyn = []
 
    def off(self, l):
        o = np.zeros(3)
        o[self.up_i] = l * self.dz
        return o
 
    def add_static(self):
        for l, e in enumerate(self.edges):
            c = tuple(0.5 * (np.array(COLORS[l % 6]) + 1.0))   # lighter than the nodes
            self.vis.add_geometry(lineset(self.layers[l] + self.off(l), e, c))
        self.vis.add_geometry(o3d.geometry.TriangleMesh.create_coordinate_frame(size=2.0))
 
    def add(self, g):
        self.vis.add_geometry(g, reset_bounding_box=False)
        self.dyn.append(g)
 
    def rebuild(self):
        for g in self.dyn:
            self.vis.remove_geometry(g, reset_bounding_box=False)
        self.dyn = []
        res = analyse(self.layers, self.rhos, self.p)
        for l, pos in enumerate(self.layers):
            pc = o3d.geometry.PointCloud()
            pc.points = o3d.utility.Vector3dVector(pos + self.off(l))
            pc.paint_uniform_color(COLORS[l % 6] if l < len(res) else DIM)
            self.add(pc)
        for r in res:
            l, o = r["l"], self.off(r["l"])
            pos, pp = self.layers[l], self.p + o
            for key, col in (("s1", GREEN), ("s2", TEAL)):
                if r[key] is None:
                    continue
                c = pos[r[key]] + o
                self.add(wire_sphere(c, r["r"], col))
                self.add(lineset([pp, c], [[0, 1]], col))
            self.add(marker(pp, 0.12 + 0.05 * l, RED if r["add"] else DARK))
        print(summary(res))
 
    def move(self, axis, delta):
        self.p[axis] += delta
        self.rebuild()
        return False
 
    def reset(self):
        self.p = self.p0.copy()
        self.rebuild()
        return False
 
    def keys(self):
        k, s = self.vis.register_key_callback, self.step
        k(262, lambda v: self.move(self.h[0], +s))      # right
        k(263, lambda v: self.move(self.h[0], -s))      # left
        k(265, lambda v: self.move(self.h[1], +s))      # up
        k(264, lambda v: self.move(self.h[1], -s))      # down
        k(266, lambda v: self.move(self.up_i, +s))      # page up
        k(267, lambda v: self.move(self.up_i, -s))      # page down
        k(268, lambda v: self.reset())                  # home
 
 
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--npz", help="map saved by save_mlatc_map (layer_i_positions / node_ids / edges)")
    ap.add_argument("--rho", type=float, default=0.5)
    ap.add_argument("--alpha", type=float, default=4.0)
    ap.add_argument("--layers", type=int, default=4, help="demo graph only")
    ap.add_argument("--up", choices=["z", "y"], default="z")
    ap.add_argument("--dz", type=float, default=6.0, help="vertical spacing between layers")
    ap.add_argument("--step", type=float, default=0.25, help="metres per key press")
    ap.add_argument("--p", type=float, nargs=3, help="start position of p (x y z in display axes)")
    a = ap.parse_args()
 
    if a.npz:
        layers, edges = npz_layers(a.npz)
    else:
        layers = demo_layers(a.rho, a.alpha, a.layers, a.up)
        edges = [pair_edges(p, a.rho * a.alpha ** l) for l, p in enumerate(layers)]
    rhos = [a.rho * a.alpha ** l for l in range(len(layers))]
    print("nodes per layer:", [len(p) for p in layers], "rho per layer:", rhos)
 
    p = a.p or ([23.0, 5.0, 1.2] if a.up == "z" else [23.0, 1.2, 5.0])
    vis = o3d.visualization.VisualizerWithKeyCallback()
    vis.create_window("MLATC vigilance (3D)", width=1280, height=800)
    vis.get_render_option().point_size = 5.0
    app = App(vis, layers, edges, rhos, a.up, a.dz, p, a.step)
    app.add_static()
    app.rebuild()
    app.keys()
    vis.run()
    vis.destroy_window()
 
 
if __name__ == "__main__":
    main()
 