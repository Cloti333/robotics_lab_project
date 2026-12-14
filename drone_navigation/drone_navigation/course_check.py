"""Is the obstacle course really only for a drone that changes height?

Works on the true geometry (kuka_gazebo/world/obstacle_course.yaml), not on the drone's map.
  ground robot   a robot as small as the drone, on the floor, from the station to the table
  one height     a drone that keeps one height all the way, for every height up to the roof
  with climbs    the drone, free to change height

  ros2 run drone_navigation course_check [course.yaml]
"""

import os
import sys

import cv2
import numpy as np
import yaml

RES = 0.05


def blocked_at(course, z_low, z_high, radius):
    """Cells where a disk of this radius, occupying z_low .. z_high, touches something."""
    nx = int(round((course["x_max"] - course["x_min"]) / RES))
    ny = int(round((course["y_max"] - course["y_min"]) / RES))
    grid = np.zeros((ny, nx), dtype=np.uint8)
    grid[0, :] = grid[-1, :] = grid[:, 0] = grid[:, -1] = 1
    for x, y, z, sx, sy, sz in course["boxes"]:
        if z - sz / 2 < z_high and z + sz / 2 > z_low:
            c0, c1 = ((np.array([x - sx / 2, x + sx / 2]) - course["x_min"]) / RES).round().astype(int)
            r0, r1 = ((np.array([y - sy / 2, y + sy / 2]) - course["y_min"]) / RES).round().astype(int)
            grid[max(r0, 0):r1, max(c0, 0):c1] = 1
    k = int(np.ceil(radius / RES))
    yy, xx = np.mgrid[-k:k + 1, -k:k + 1]
    return cv2.dilate(grid, (xx ** 2 + yy ** 2 <= (radius / RES) ** 2).astype(np.uint8)) > 0


def cell(course, xy):
    return (int((xy[1] - course["y_min"]) / RES), int((xy[0] - course["x_min"]) / RES))


def connected(free, a, b):
    _, labels = cv2.connectedComponents(free.astype(np.uint8), connectivity=4)
    return labels[a] > 0 and labels[a] == labels[b]


def check(course, start, goal, radius=0.40, below=0.06, above=0.15, height=0.2, step=0.1):
    """(ground robot passes, [single heights that pass], passes with height changes)"""
    a, b = cell(course, start), cell(course, goal)
    ground = connected(~blocked_at(course, 0.02, height, radius), a, b)
    heights = np.round(np.arange(0.2, 8.2, step), 2)
    free = np.stack([~blocked_at(course, z - below, z + above, radius) for z in heights])
    single = [float(z) for z, f in zip(heights, free) if connected(f, a, b)]
    # 3D flood fill: spread in every height, then to the heights above and below
    seen = np.zeros_like(free)
    seen[:, a[0], a[1]] = free[:, a[0], a[1]]
    while True:
        before = seen.sum()
        for i in range(len(free)):
            _, labels = cv2.connectedComponents(free[i].astype(np.uint8), connectivity=4)
            hit = np.unique(labels[seen[i]])
            seen[i] |= np.isin(labels, hit[hit > 0])
        seen[1:] |= seen[:-1] & free[1:]
        seen[:-1] |= seen[1:] & free[:-1]
        if seen.sum() == before:
            break
    return bool(ground), single, bool(seen[:, b[0], b[1]].any())


def main():
    args = [a for a in sys.argv[1:] if a.endswith(".yaml")]
    if args:
        path = args[0]
    else:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory("kuka_gazebo"), "world", "obstacle_course.yaml")
    with open(path) as f:
        course = yaml.safe_load(f)
    start, goal = (21.8, 0.0), (2.6, 0.0)  # station, next to the KUKA table
    ground, single, climbs = check(course, start, goal)
    word = {True: "CAN reach the arm", False: "can NOT reach the arm"}
    print(f"COURSE CHECK ground robot (0.8 m wide, 0.2 m tall): {word[ground]}")
    print("COURSE CHECK drone at one constant height: " + (
        f"CAN, at {single} m" if single else "can NOT, at any height from 0.2 to 8.1 m"))
    print(f"COURSE CHECK drone that climbs and descends: {word[climbs]}")


if __name__ == "__main__":
    main()
