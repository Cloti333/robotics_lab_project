#!/usr/bin/env python3
"""Writes world/obstacle_world.sdf and world/obstacle_course.yaml: the obstacle course.

The empty depot, the KUKA cell of depot_world.sdf at its place, and between the cell and the
drone's station three walls of stacked boxes, from side to side and up to the roof. Each wall
has one opening, at a different height and side, and none of them touches the floor.
The yaml has every obstacle as a box, for course_check and the referee.

  python3 make_obstacle_world.py     (run from anywhere; edit WALLS and PILES to change it)
World frame as in depot_world: tabletops at z = 0, floor at z = -0.8. Heights below are above
the floor.
"""

import os
import random
import re

import yaml

FLOOR = -0.8
Y_MIN, Y_MAX, TOP = -7.63, 7.37, 8.4
DEPTH = 0.8
# x, centre y and height of the opening, width, height
WALLS = [
    {"name": "high", "x": 17.8, "y": -4.0, "z": 3.4, "w": 1.8, "h": 1.3},
    {"name": "low", "x": 12.6, "y": 4.0, "z": 1.15, "w": 1.8, "h": 1.3},
    {"name": "middle", "x": 7.4, "y": -3.5, "z": 2.3, "w": 1.8, "h": 1.3},
]
# x, y, size x, size y, height
PILES = [
    (20.0, 5.2, 1.4, 1.4, 1.8), (22.8, -5.6, 1.2, 1.6, 1.2),
    (15.2, 0.2, 1.1, 1.6, 3.0), (15.6, 5.9, 1.2, 1.2, 2.0), (15.0, -6.2, 1.2, 1.2, 1.2),
    (10.0, 0.4, 1.1, 1.4, 2.6), (10.4, -6.0, 1.4, 1.2, 1.4), (9.6, 6.2, 1.2, 1.2, 2.2),
    (4.6, -5.8, 1.4, 1.4, 2.0), (4.6, 5.0, 1.4, 1.4, 1.8),
    (-4.2, 5.6, 1.6, 1.4, 2.4), (-4.4, -5.6, 1.4, 1.6, 1.6),
]
COLOURS = ["0.62 0.46 0.28", "0.55 0.40 0.24", "0.68 0.52 0.34", "0.50 0.37 0.22",
           "0.28 0.36 0.45", "0.33 0.42 0.36"]  # cardboard, grey-blue, grey-green: no red, no white


def wall_boxes(w):
    """The solid part of a wall: four boxes around its opening (x, y, z, sx, sy, sz)."""
    left, right = w["y"] - w["w"] / 2, w["y"] + w["w"] / 2
    low, high = w["z"] - w["h"] / 2, w["z"] + w["h"] / 2
    out = []
    for y0, y1, z0, z1 in ((Y_MIN, Y_MAX, 0.0, low), (Y_MIN, Y_MAX, high, TOP),
                           (Y_MIN, left, low, high), (right, Y_MAX, low, high)):
        out.append([w["x"], (y0 + y1) / 2, (z0 + z1) / 2, DEPTH, y1 - y0, z1 - z0])
    return out


def geometry(b):
    x, y, z, sx, sy, sz = b
    return (f"<pose>{x:.3f} {y:.3f} {z + FLOOR:.3f} 0 0 0</pose><geometry><box>"
            f"<size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>")


def crates(box, rng, size=1.25):
    """Visuals only: the box drawn as a stack of crates with thin joints."""
    x, y, z, sx, sy, sz = box
    ny, nz = max(1, round(sy / size)), max(1, round(sz / (0.75 * size)))
    out = []
    for i in range(ny):
        for k in range(nz):
            dy, dz = sy / ny, sz / nz
            out.append(([x, y - sy / 2 + (i + 0.5) * dy, z - sz / 2 + (k + 0.5) * dz,
                         sx - rng.uniform(0.0, 0.04), dy - 0.015, dz - 0.015], rng.choice(COLOURS)))
    return out


def model(name, boxes, rng):
    out = [f"    <model name='{name}'>\n      <static>true</static>\n      <link name='link'>\n"]
    for i, b in enumerate(boxes):
        out.append(f"        <collision name='c{i}'>{geometry(b)}</collision>\n")
        # dark core behind the joints: no light and no lidar ray goes through them
        core = b[:3] + [b[3] - 0.06, b[4] - 0.002, b[5] - 0.002]
        out.append(f"        <visual name='core{i}'>{geometry(core)}<material><ambient>0.1 0.08 0.06 1"
                   "</ambient><diffuse>0.1 0.08 0.06 1</diffuse></material></visual>\n")
        for j, (c, colour) in enumerate(crates(b, rng)):
            out.append(f"        <visual name='v{i}_{j}'>{geometry(c)}<material><ambient>{colour} 1"
                       f"</ambient><diffuse>{colour} 1</diffuse></material></visual>\n")
    return "".join(out) + "      </link>\n    </model>\n"


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    world = os.path.join(here, "..", "world")
    rng = random.Random(4)
    depot = open(os.path.join(world, "depot_world.sdf")).read()
    shell = open(os.path.join(here, "..", "..", "drone_navigation", "worlds",
                              "window_world.sdf")).read()

    walls = {w["name"]: wall_boxes(w) for w in WALLS}
    piles = [[x, y, h / 2, sx, sy, h] for x, y, sx, sy, h in PILES]
    course = "".join(model(f"wall_{n}", b, rng) for n, b in walls.items())
    course += "".join(model(f"pile_{i}", [b], rng) for i, b in enumerate(piles))

    # The building without its racks, boxes and roof (the roof would hide the course from above)
    empty = re.search(r"    <model name='empty_depot'>.*?</model>\n", shell, re.S)[0]
    empty = re.sub(r"        <visual name='ROOF'>.*?</visual>\n", "", empty, flags=re.S)
    empty = empty.replace("<static>true</static>",
                          f"<static>true</static>\n      <pose>9.0 0.0 {FLOOR} 0 0 0</pose>", 1)
    camera = """    <!-- Observer camera above the course, for pictures only -->
    <model name='observer'>
      <static>true</static>
      <pose>9 0 23 0 1.5708 1.5708</pose>
      <link name='link'>
        <sensor name='camera' type='camera'>
          <topic>observer/image</topic><always_on>true</always_on><update_rate>2</update_rate>
          <camera>
            <horizontal_fov>1.12</horizontal_fov>
            <image><width>1600</width><height>900</height></image>
            <clip><near>0.1</near><far>60</far></clip>
          </camera>
        </sensor>
      </link>
    </model>
"""
    text = re.sub(r"    <!--\n      Warehouse from.*?    <model name='depot_collision'>.*?</model>\n",
                  lambda _: "    <!-- Generated by scripts/make_obstacle_world.py: do not edit -->\n"
                  + empty + course + camera, depot, flags=re.S)
    assert "depot_collision" not in text and "fuel.gazebosim.org/1.0/OpenRobotics/models/Depot</uri>" not in text
    text = text.replace("<world name='depot'>", "<world name='obstacle'>", 1)
    # The poses sent to the Gazebo window: 15 Hz is enough to watch, and much lighter than 60
    scene = "filename='ignition-gazebo-scene-broadcaster-system'/>"
    assert scene in text
    text = text.replace(scene, scene[:-2] + ">\n      <dynamic_pose_hertz>15</dynamic_pose_hertz>"
                        "\n      <state_hertz>15</state_hertz>\n    </plugin>", 1)
    with open(os.path.join(world, "obstacle_world.sdf"), "w") as f:
        f.write(text)

    # Everything solid, heights above the floor, for the checks
    table = [[0.6, 0.0, 0.75, 2.4, 2.0, 0.1]]
    with open(os.path.join(world, "obstacle_course.yaml"), "w") as f:
        yaml.safe_dump({"floor_z": FLOOR, "y_min": Y_MIN, "y_max": Y_MAX, "x_min": -6.0, "x_max": 24.0,
                        "openings": WALLS, "boxes": [b for v in walls.values() for b in v] + piles,
                        "table": table}, f, default_flow_style=None, sort_keys=False)


if __name__ == "__main__":
    main()
