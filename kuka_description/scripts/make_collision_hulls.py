#!/usr/bin/env python3
"""Writes meshes/kr70_r2100/collision_hull/*.stl: light collision shapes for the simulation.

The CAD collision meshes have up to 66000 triangles, and checking them took two thirds of the
physics time of the whole simulation. Each link gets its convex hull, made from its extreme
points in DIRECTIONS directions spread over the sphere (a few mm inside the exact hull).

  python3 make_collision_hulls.py      (run from anywhere, needs numpy and scipy)
"""

import glob
import os

import numpy as np
from scipy.spatial import ConvexHull

DIRECTIONS = 120
MAX_SIZE = 2.0  # m: base_link.stl has a few stray triangles in millimetres, up to 748 "m" away
BASE_GAP = 0.002  # m: the base would otherwise lie in contact with the table at every step


def read_stl(path):
    data = open(path, "rb").read()
    count = int.from_bytes(data[80:84], "little")
    if len(data) == 84 + 50 * count:
        kind = np.dtype([("normal", "<f4", 3), ("points", "<f4", (3, 3)), ("attr", "<u2")])
        return np.frombuffer(data, kind, count, 84)["points"].reshape(-1, 3).astype(float)
    words = [line.split()[1:4] for line in data.decode().splitlines() if line.strip().startswith("vertex")]
    return np.array(words, dtype=float)


def hull(points):
    k = np.arange(DIRECTIONS) + 0.5
    polar, turn = np.arccos(1 - 2 * k / DIRECTIONS), np.pi * (1 + 5 ** 0.5) * k
    directions = np.stack([np.cos(turn) * np.sin(polar), np.sin(turn) * np.sin(polar), np.cos(polar)], 1)
    directions = np.vstack([directions, np.eye(3), -np.eye(3)])
    extreme = np.unique(points[np.argmax(directions @ points.T, axis=1)], axis=0)
    h = ConvexHull(extreme)
    triangles = extreme[h.simplices]
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    flip = np.einsum("ij,ij->i", normals, h.equations[:, :3]) < 0
    triangles[flip] = triangles[flip][:, ::-1]
    return triangles, h.equations[:, :3]


def main():
    meshes = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "meshes", "kr70_r2100")
    os.makedirs(os.path.join(meshes, "collision_hull"), exist_ok=True)
    for path in sorted(glob.glob(os.path.join(meshes, "collision", "*.stl"))):
        points = read_stl(path).reshape(-1, 3, 3)
        stray = np.any(np.abs(points) > MAX_SIZE, axis=(1, 2))
        points = points[~stray].reshape(-1, 3)
        name = os.path.basename(path)
        if name == "base_link.stl":
            points[:, 2] = np.maximum(points[:, 2], points[:, 2].min() + BASE_GAP)
        triangles, normals = hull(points)
        out = np.zeros(len(triangles), np.dtype([("n", "<f4", 3), ("p", "<f4", (3, 3)), ("a", "<u2")]))
        out["n"], out["p"] = normals, triangles
        with open(os.path.join(meshes, "collision_hull", name), "wb") as f:
            f.write(b"\0" * 80 + len(out).to_bytes(4, "little") + out.tobytes())
        outside = float(np.max(np.max(points @ normals.T, axis=0)
                               - np.max(triangles.reshape(-1, 3) @ normals.T, axis=0)))
        print(f"{name}: {len(points) // 3} -> {len(out)} triangles, "
              f"size {np.round(np.ptp(points, axis=0), 3)}, CAD sticks out by at most {outside * 1000:.1f} mm"
              + (f", {stray.sum()} stray triangles dropped" if stray.any() else ""))


if __name__ == "__main__":
    main()
