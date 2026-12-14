#!/usr/bin/env python3
"""Count final map nodes still inside the disappearing_wall box (divider_room)."""
from pathlib import Path
 
import numpy as np
import pandas as pd
 
BOXES_FILE = Path("/home/faza/topoMapWs/src/scenarios/groundTruths/divider_room.boxes")
WALL_NAME = "disappearing_wall"
 
BASE = Path("/home/faza/topoMapWs/zused/one80")
RUNS = [
    # BASE / "wdivider_ideal_atc_free_20261202_225805",
    # BASE / "wdivider_ideal_atc_nofree_20261202_225831",
    # BASE / "wdivider_ideal_mlatc_free_20261202_225735",
    # BASE / "wdivider_ideal_mlatc_nofree_20261202_225853",

# 180 .25
    BASE / "wdivider_ideal_atc_free_20261203_062200",
    BASE / "wdivider_ideal_atc_nofree_20261203_062348",
    BASE / "wdivider_ideal_mlatc_free_20261203_062234",
    BASE / "wdivider_ideal_mlatc_nofree_20261203_062309",

# .3
    # BASE / "wdivider_ideal_atc_free_20261203_024708",
    # BASE / "wdivider_ideal_atc_nofree_20261203_024644",
    # BASE / "wdivider_ideal_mlatc_free_20261203_024322",
    # BASE / "wdivider_ideal_mlatc_nofree_20261203_024618",

]
NODE_FILES = ["map_final_layer0_nodes.csv", "map_layer0_nodes.csv"]
TOL = 0.05              # box margin [m]
FLOOR_CLEARANCE = 0.15  # ignore floor nodes
 
 
def load_box(path, name):
    for line in open(path):
        t = line.split()
        if t and t[0] == name:
            v = np.array(list(map(float, t[1:16])))
            return v[0:3], v[3:12].reshape(3, 3), v[12:15]
    raise SystemExit(f"box '{name}' not found in {path}")
 
 
def count_inside(xyz, box):
    centre, rot, half = box
    lx, ly, lz = ((xyz - centre) @ rot).T
    inside = (
        (np.abs(lx) <= half[0] + TOL)
        & (np.abs(ly) <= half[1] - TOL)
        & (lz >= -half[2] + FLOOR_CLEARANCE)
        & (lz <= half[2] + TOL)
    )
    return int(inside.sum())
 
 
def main():
    wall = load_box(BOXES_FILE, WALL_NAME)
    for run in RUNS:
        csv = next((run / n for n in NODE_FILES if (run / n).is_file()), None)
        if csv is None:
            print(f"{run.name}: no nodes csv")
            continue
        xyz = pd.read_csv(csv)[["x", "y", "z"]].to_numpy(dtype=float)
        print(f"{run.name}: {count_inside(xyz, wall)} nodes in wall (of {len(xyz)})")
 
 
if __name__ == "__main__":
    main()
 