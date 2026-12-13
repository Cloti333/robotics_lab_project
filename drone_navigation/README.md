# drone_navigation

Mapping, exploration and Nav2 navigation for the quadcopter in the depot. The drone has a 3D lidar; its point cloud is cut into a few horizontal **flight layers**, and Nav2 plans in 2D on the layer the drone flies in. Before every leg Nav2 plans the path at each height, and the drone (`delivery_mission/drone_mission`) flies the one with the shortest 3D path.

```
3D lidar (/quadcopter/lidar/points)
  ├─ cloud_slicer ──> /quadcopter/scan      (fixed band, world z 0.4..1.4) ──> slam_toolbox / AMCL
  │               └─> /quadcopter/nav_scan  (active layer ± 0.5 m)        ──> Nav2 obstacle layers
  └─ layer_mapper ──> /drone_map/layer_i    (one 2D map per flight layer)
                  ├─> /nav_map              (active layer)                ──> Nav2 global static layer
                  └─> /drone_map/voxels     (3D voxel map, 0.1 m)         ──> RViz, saved as voxels.pcd
coverage_explorer: sends Nav2 goals until the downward camera has seen the whole free space
```

## Nodes

| Node | What it does |
|---|---|
| `odom_tf` | Splits `/quadcopter/odom` into `odom -> base_footprint` (x, y, yaw) and `base_footprint -> base_link` (z, roll, pitch), so Nav2 and slam_toolbox see a planar robot |
| `cloud_slicer` | Turns the 3D cloud into two `LaserScan`s around `base_footprint`: a fixed height band for SLAM/AMCL (so the 2D map does not change with the flight height) and the band of the active flight layer for obstacle avoidance |
| `layer_mapper` | For each layer and 0.1 m cell, counts the lidar hits and the rays that went through (see "Which gaps are used"), and keeps a 0.1 m voxel set. Service `/layer_mapper/save` (std_srvs/Trigger) writes everything to `map_dir`; `load:=true` reads it back |
| `coverage_explorer` | explore_lite-style exploration, but for the camera: it marks what the downward camera has seen (`seen_radius` 1.2 m around the drone) and sends `navigate_to_pose` goals to blocks of not-yet-seen cells that are free both in `/map` and at the flight height (`/nav_map`), nearest first (unseen cells / (1 + way)²). It gives a goal up if the drone does not move for 12 s, and waits for Nav2 to finish cancelling a goal before it sends the next. Same topics as explore_lite: `/explore/resume` (Bool) and `/explore/status`. slam_toolbox adds a scan only after the drone has moved 0.3 m, so right after the take-off the map is almost empty: the explorer then makes up to 5 short hops inside the known area, and reports "done" only after 10 planning cycles in a row without a goal |

Lidar-frontier exploration (explore_lite) ends as soon as the lidar has mapped the depot, which takes a few seconds, while the camera has seen only a small part of the floor. That is why the explorer covers what the camera saw instead.

## Flight layers

`layer_heights` (default `0.9 1.4 1.9 2.4 2.9`, world z; tables at 0, floor at -0.8; any number of heights works), each map holding the points within ±`band_half` (0.5 m), so together they cover z 0.4 to 3.4. The exploration flies at the highest one (`explore_layer` -1). For each leg the mission:

1. picks an approach point 0.9 to 1.8 m from the cross, free at every height and with 0.2 m of extra clearance if possible;
2. for every height, checks that the vertical column above the start and the goal is free, and asks Nav2 for the path at that height;
3. takes the height with the shortest 3D path = Nav2 path + climb at the start + descent at the goal, all in metres;
4. climbs vertically, publishes the layer on `/quadcopter/active_layer`, sends the goal to Nav2, flies the Nav2 `cmd_vel` in x/y while it holds the layer height itself, then descends to the cross and lands on it with the camera.

The comparison is in the log, for example:

```
Heights compared for the leg to the white cross (1.2 s), approach point (2.25, 0.05):
  z = 0.9 m: Nav2 path 25.78 m + vertical 0.85 m = 26.63 m
  z = 1.4 m: Nav2 path 25.38 m + vertical 1.85 m = 27.22 m
  z = 1.9 m: Nav2 path 20.49 m + vertical 2.85 m = 23.34 m  <- shortest
  z = 2.4 m: Nav2 path 25.27 m + vertical 3.85 m = 29.11 m
  z = 2.9 m: Nav2 path 20.50 m + vertical 4.85 m = 25.35 m
```

At 1.9 m the drone flies through the barrel rack next to the station, between the lower and the upper barrels. It took the same height on the way back (22.45 m).

The paths come from a second Nav2 `planner_server` (`config/height_planner.yaml`, action `/height_planner/compute_path_to_pose`) with the same planner, robot radius and inflation as the one that flies. The mission publishes the map of one height at a time on `/quadcopter/plan_map` and asks for the path only when the planner's costmap shows exactly that map. Nav2 keeps some distance from obstacles, so "shortest" means the shortest of the paths it would really fly. `climb_weight` (1.0, parameter of `drone_mission`) above 1 makes climbing count more than level flight.

A saved map can only be flown at the heights it was recorded for: with `nav_mode:=map` the launch file takes the heights from the map and says so. To get other heights, record a new map with `nav_mode:=explore`.

### Changing height during a leg

If Nav2 has no path at any single height, `plan_route` (in `layer_planner.py`) runs one A* over all the layers together, where going up or down between two adjacent layers is a move like the others, with the same metres as cost. This is only a fallback: it has been flown in a test that forced it, and no normal mission has needed it.

- Climbs and descents need 0.2 m more clearance than level flight.
- The route is split into flat pieces. Nav2 flies each piece, and between two pieces the mission stops, changes the height (`CLIMB`) and publishes the new layer. A passage below an obstacle is a piece of its own, so that Nav2 takes that passage.
- The planned 3D route is on `/quadcopter/route` (magenta in the RViz configuration).
- `change_height:=false` (parameter of `drone_mission`) switches the height changes off.

### Which gaps are used

The depot barrel rack next to the station has free space from about z 1.3 to 2.5 between the lower and the upper barrels. Obstacles seen in a higher layer also block the layers below (`fill_layers`, in the planner and in `/nav_map`), unless the lidar has really seen free space there. The `layer_mapper` follows the lidar rays (up to 10 m) and records, for each layer and cell, if they crossed the three 0.2 m slices around the flight height. A part of a rack that was never observed stays closed.

A cell is an obstacle with at least `min_hits` (3) hits, and only if the hits are at least `hit_ratio` (3 %) of the rays that went through it. Without this second condition stray points add up in a long flight and close real gaps.

The planner has offline tests: `cd drone_navigation && python3 -m pytest test`.

## Mission behaviour

- **False crosses.** In the exploration a white blob counts as the cross only if it overlaps an ideal plus sign by at least 60 % (`plus_iou` in `cross_detector.py`; light patches on the floor were mostly below 55 %, at most 62 % in the tests; the real cross gives about 88 %) and if three detections in a row agree within 15 cm. If the cross is then not there from close by (20 s in SEARCH), the mission remembers the spot as false and explores again.
- **Stalls.** If the drone does not move 0.3 m for 10 s during a Nav2 leg, the mission cancels the goal. Close to the approach point, with the way down free, it descends from where it is; otherwise it plans the leg again.
- **Position hold.** The velocity controller has a constant offset along the body axes (about 0.07 m/s backwards; the lidar mounted behind the centre is the likely cause). `drone_mission` learns it with an integral term (`ki_xy`, active within 25 cm of the target). Without it the drone stops about 7 cm from the cross and never lands. The same term holds the position when Nav2 sends no velocity, otherwise the drone slides slowly.

## Two missions

```bash
# 1st mission: no map. Explore at 2.9 m with slam_toolbox until the camera finds the white cross,
# land, get loaded, fly back to the green cross. Maps and cross positions are saved in map_dir.
ros2 launch delivery_mission delivery.launch.py nav_mode:=explore map_dir:=$HOME/ros2_ws/src/drone_maps_new

# Later missions: load the saved maps, localise with AMCL, go straight to the remembered white cross,
# then back to the green one.
ros2 launch delivery_mission delivery.launch.py nav_mode:=map
```

### The saved map

`drone_maps/` is the default `map_dir`. It holds the final map of the depot, recorded on 13 December 2026 at the five heights. An exploration without `map_dir` overwrites it. The folder is on the mounted volume, so it survives the `--rm` container.


| File | Content |
|---|---|
| `slam_map.pgm/.yaml` | slam_toolbox 2D map, used by `map_server` + AMCL in map mode |
| `layer_i.pgm/.yaml`, `layers.npz` | flight-layer maps (hit counts, observed free space, ray counts) |
| `voxels.pcd` | 3D voxel map (view it with `pcl_viewer` or in RViz on `/drone_map/voxels`) |
| `octomap.bt`, `octomap.ot` | the same voxels as an OctoMap, 0.1 m, occupied cells only (view it with `octovis`). Nothing in the project reads it. It was converted by hand from `voxels.pcd`: a new exploration does not update it |
| `mission_memory.yaml` | world positions of the white and green crosses measured by the camera |

## Launch

`navigation.launch.py` is included by `delivery.launch.py` (it can also run alone). Arguments: `nav_mode` (explore|map), `map_dir`, `nav2_params`, `layer_heights`, `band_half`, `seen_radius`, `start_x`/`start_y`/`start_yaw` (AMCL initial pose in map mode).

Nav2 uses its own behaviour tree, `config/navigate_to_pose_drone.xml`: recovery only clears the costmaps and waits, without the default spin and back-up. The heading stays fixed in flight (Nav2 sends no yaw rate, `drone_mission` holds it).

Nav2: `config/nav2_params.yaml` (DWB with holonomic sampling, NavFn, robot radius 0.4 m, global static layer on `/nav_map`, obstacle layers on `/quadcopter/nav_scan`). slam_toolbox: `config/slam_toolbox.yaml` (online async, frames `quadcopter/...`).

The drone's odometry is Gazebo ground truth, so `odom` coincides with the world. In explore mode slam_toolbox still publishes `map -> odom` and builds the map from the lidar scans; in map mode AMCL does the localisation against the saved map. Since the odometry has no drift, both only make very small corrections here.

## Dependencies

`ros-humble-navigation2`, `ros-humble-nav2-bringup`, `ros-humble-slam-toolbox` (AMCL and map_server are part of navigation2), python3-numpy, python3-opencv, python3-yaml. The 3D map is the package's own voxel set instead of OctoMap, so nothing else has to be installed. If the course image lacks Nav2 or slam_toolbox, `apt install` them in the container; with `--rm` they must be installed again after each restart (or added to the image).

## Visualise

```bash
rviz2 -d ~/ros2_ws/src/drone_navigation/config/drone_nav.rviz --ros-args -p use_sim_time:=true
```

The configuration uses the fixed frame `map` and shows: Map on `/map` (SLAM) and `/drone_map/layer_0..4`, PointCloud2 on `/drone_map/voxels` and `/quadcopter/lidar/points`, LaserScan on `/quadcopter/nav_scan`, Path on `/plan`, Map on `/explore/seen` (what the camera has covered).

## Window test

A separate test (own world, own map folder, nothing of the delivery mission): the depot is empty except for a wall with one window, and the drone has to reach a point on the other side. It starts hovering at any height and is told neither its height nor its position, nor that there is a wall.

```bash
ros2 launch delivery_mission window_test.launch.py start_z:=3.5
ros2 launch delivery_mission window_test.launch.py start_z:=0.5 window_y:=-3.0 window_z:=3.5
rviz2 -d $(ros2 pkg prefix drone_navigation)/share/drone_navigation/config/window_test.rviz --ros-args -p use_sim_time:=true
```

1. `lidar_odom` measures the height above the floor with the lidar. Horizontal odometry starts at zero and drifts on purpose (2 cm and 0.002 rad per metre); slam_toolbox corrects it.
2. `window_mission` flies one vertical sweep, 0.6 to 4.6 m, so that `layer_mapper` maps 11 heights.
3. Nav2 plans at every height, and the drone flies the shortest 3D path (code of `drone_mission`). If there is none, it sweeps again from another place (not needed in the flights so far).
4. `window_referee` compares everything with the true pose from Gazebo. The drone does not see its output.

| Start height, window centre | Height flown | Time | Closest to the frame | Distance from the goal |
|---|---|---|---|---|
| 0.5 m, 2.1 m | 2.2 m | 49 s | 17 cm | 17 cm |
| 1.5 m, 2.1 m | 2.2 m | 52 s | 17 cm | 10 cm |
| 3.5 m, 2.1 m | 2.2 m | 51 s | 20 cm | 17 cm |
| 0.5 m, 3.5 m | 3.8 m, then 3.4 m | 61 s | 29 cm | 14 cm |

Limits: the attitude and the horizontal motion still come from the simulated odometry; the window must be between about 0.6 and 4.6 m high and larger than the drone (0.8 m) plus its safety margin.
