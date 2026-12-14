#!/usr/bin/env python3

import numpy as np
import open3d as o3d

GT_PATH = "/home/faza/topoMapWs/src/scenarios/groundTruths/gt_winding.npz"


def surface_colors(points, names, centers, rotations, halves):
    closest = np.full(len(points), np.inf)
    owner = np.zeros(len(points), dtype=int)

    for i, (center, rotation, half) in enumerate(zip(centers, rotations, halves)):
        local = (points - center) @ rotation
        q = np.abs(local) - half
        outside = np.linalg.norm(np.maximum(q, 0.0), axis=1)
        inside = np.minimum(q.max(axis=1), 0.0)
        distance = np.abs(outside + inside)
        nearer = distance < closest
        closest[nearer] = distance[nearer]
        owner[nearer] = i

    owner_names = np.char.lower(np.asarray(names, dtype=str)[owner])
    colors = np.tile([0.45, 0.45, 0.45], (len(points), 1))
    colors[np.char.find(owner_names, "floor") >= 0] = [0.25, 0.25, 0.25]
    colors[np.char.find(owner_names, "wall") >= 0] = [0.6, 0.6, 0.6]
    return colors


def visualize_ground_truth():
    data = np.load(GT_PATH, allow_pickle=False)

    points = data["surface"]
    centers = data["centers"]
    rotations = data["Rs"]
    halves = data["halves"]
    names = data["names"]

    # Surface point cloud
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points)
    pcd.colors = o3d.utility.Vector3dVector(
        surface_colors(points, names, centers, rotations, halves))

    geometries = [pcd]

    # Oriented bounding boxes
    for center, R, half in zip(centers, rotations, halves):
        bbox = o3d.geometry.OrientedBoundingBox(
            center=center,
            R=R,
            extent=2.0 * half
        )

        bbox.color = [1.0, 0.2, 0.1]
        geometries.append(bbox)

    # Coordinate frame
    frame = o3d.geometry.TriangleMesh.create_coordinate_frame(
        size=1.0,
        origin=[0, 0, 0]
    )
    geometries.append(frame)

    print(f"Ground truth: {GT_PATH}")
    print(f"Models: {sorted(set(names))}")
    print(f"Bounding boxes: {len(centers)}")
    print(f"Surface points: {len(points)}")
    print("Surface colors: floor = dark gray, walls = gray")

    o3d.visualization.draw_geometries(
        geometries,
        window_name="Ground Truth 3D Visualizer",
        width=1280,
        height=800,
        point_show_normal=False
    )


if __name__ == "__main__":
    visualize_ground_truth()