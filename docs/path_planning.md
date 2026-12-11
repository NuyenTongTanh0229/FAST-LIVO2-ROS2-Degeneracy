# Path planning with Nav2 on a FAST-LIVO2 map

This guide turns the 3D map built by FAST-LIVO2 into a 2D occupancy grid and uses **Nav2** to plan
collision-free paths. You click a goal in RViz, and Nav2 computes an A* path around the obstacles.

> Newer College is a **handheld** dataset, so there is no robot. This guide uses only the
> **planning** part of Nav2 (`map_server` + `planner_server`). It does not cover controllers or robot motion.

```
FAST-LIVO2 ──► PCD map ──► pcd_to_map.py ──► map.pgm + map.yaml ──► Nav2 map_server
                                                                       │
                     RViz "2D Goal Pose" ──► nav2_goal_planner ──► planner_server (A*) ──► /plan
```

Prerequisites: the workspace is built and SLAM runs ([README Sections 4–6](../README.md#4-installation)).
Nav2 is installed by `scripts/install_deps.sh`, or manually with `sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup`.

## Files

| File | Role |
|---|---|
| `scripts/pcd_to_map.py` | PCD → `map.pgm` + `map.yaml` (Nav2 map format). Requires numpy only |
| `scripts/nav2_goal_planner.py` | node: RViz start/goal → `ComputePathToPose` action |
| `config/nav2_planner.yaml` | map_server, planner_server (NavFn A*), global costmap |
| `launch/path_planning.launch.py` | static TF `map→base_link` + map_server + planner_server + lifecycle manager + goal node + RViz |
| `rviz_cfg/path_planning.rviz` | top-down view: map, costmap, path, goal tools |

## 1. Build a 360° point-cloud map

With `img_en: 1`, the saved PCD contains only points inside the camera field of view. For navigation,
build the map with **LiDAR + IMU only**:

```yaml
# config/NewerCollege2021.yaml
      img_en: 0
```

```bash
ros2 launch fast_livo mapping_newer_college.launch.py use_rviz:=True   # terminal 1
ros2 bag play ~/code/FAST-LIVO2-ROS2/data/math-hard-003                 # terminal 2
# when playback ends: Ctrl+C in terminal 1, then wait for "... saved to: .../all_downsampled_points.pcd"
```

## 2. Convert the PCD to an occupancy grid

```bash
cd ~/code/FAST-LIVO2-ROS2
python3 scripts/pcd_to_map.py Log/PCD/all_downsampled_points.pcd -o maps/math_hard
```

Example output:

```
Loaded 3,797,037 points from Log/PCD/all_downsampled_points.pcd
Ground plane: z = +0.0937*x +0.0679*y -1.47  (tilt 6.6 deg). SLAM start (0,0,0) is 1.47 m above ground.
  note: the SLAM frame is tilted w.r.t. gravity; heights are measured from the fitted plane, so the map is still correct.
Map: 592 x 548 cells, 0.1 m/cell, x [-30.8, 28.3], y [-22.7, 32.1]
free 93,103 | occupied 17,917 | unknown 213,396 cells
Wrote maps/math_hard.pgm and maps/math_hard.yaml
```

<p align="center"><img src="images/occupancy_math_hard.png" width="60%"></p>

### How it works

1. Drop the 0.5% most distant points in x and y (`--crop-pct`), so that a few far-away returns do not inflate the map.
2. Fit a **ground plane** `z = a·x + b·y + c`. Candidates are the lowest point in each 1 m column. The plane is refined iteratively on inliers, then on all points within ±0.2 m. This handles a slightly tilted SLAM frame.
3. Compute the height above that plane for every point, then classify each 0.1 m cell:
   - **occupied** (black): at least `--min-pts` points between `--min-h` and `--max-h` above ground;
   - **free** (white): ground points (±`--ground-tol`) and no obstacle points;
   - **unknown** (grey): nothing observed.
4. Write a trinary PGM and the Nav2 YAML file (`resolution`, `origin`, thresholds).

### Options

| Option | Default | When to change |
|---|---|---|
| `--res` | `0.1` | cell size in m (`0.05` gives more detail and a bigger map) |
| `--min-h` | `0.25` | lower it to treat curbs and steps as obstacles |
| `--max-h` | `1.6` | robot height; anything higher (trees, roofs) is ignored |
| `--min-pts` | `3` | raise it if the map has speckle noise |
| `--ground-tol` | `0.15` | raise it for uneven ground with holes in the free space |
| `--ground-z` | – | force a flat ground at this z instead of fitting a plane |
| `--crop-pct` | `0.5` | `0` keeps every point |

## 3. Plan paths with Nav2

```bash
ros2 launch fast_livo path_planning.launch.py map:=$HOME/code/FAST-LIVO2-ROS2/maps/math_hard.yaml
```

> `map:=` must be an **absolute** path.

RViz opens with a top-down view showing:

- the occupancy map (`/map`);
- the **global costmap** (`/global_costmap/costmap`): obstacles inflated by `robot_radius` + `inflation_radius`;
- `base_link` at (0, 0), the place where SLAM started. This is the **default start**.

**Set a goal:** click **2D Goal Pose**, then click a **white** cell and drag to set the heading.
The green path (`/plan`) appears. The terminal prints something like:

```
[nav2_goal_planner]: Goal (12.40, -5.10) -> planning...
[nav2_goal_planner]: Path found: 186 poses, length 18.53 m, 4.2 ms
```

**Change the start:** click **2D Pose Estimate**, then click a free cell. The next goal is planned from there.

**From the command line** (no RViz needed):

```bash
ros2 action send_goal /compute_path_to_pose nav2_msgs/action/ComputePathToPose \
  "{goal: {header: {frame_id: map}, pose: {position: {x: 10.0, y: -3.0}, orientation: {w: 1.0}}},
    start: {header: {frame_id: map}, pose: {position: {x: 0.0, y: 0.0}, orientation: {w: 1.0}}},
    use_start: true, planner_id: GridBased}"
```

## 4. Nav2 parameters (`config/nav2_planner.yaml`)

| Parameter | Value | Meaning |
|---|---|---|
| `GridBased.plugin` | `nav2_navfn_planner/NavfnPlanner` | grid planner |
| `use_astar` | `true` | A* (`false` = Dijkstra) |
| `allow_unknown` | `false` | never plan through grey cells |
| `tolerance` | `0.5` | if the goal is blocked, accept a point within 0.5 m |
| `robot_radius` | `0.3` | robot footprint radius (m) |
| `inflation_radius` | `0.6` | how far from obstacles the cost decays |
| `cost_scaling_factor` | `3.0` | lower values keep paths further from walls |

To try the **Smac 2D** planner (A* with path smoothing), replace the plugin block:

```yaml
    GridBased:
      plugin: "nav2_smac_planner/SmacPlanner2D"
      tolerance: 0.5
      allow_unknown: false
```

Config files are symlinked (`--symlink-install`), so restarting the launch is enough. No rebuild is needed.

## Troubleshooting

| Symptom | Fix |
|---|---|
| `Package 'nav2_map_server' not found` | Install Nav2 |
| `executable 'nav2_goal_planner.py' not found` | Rebuild `fast_livo` (the script is installed by CMake) |
| No map in RViz | `map:=` must be an absolute path to the `.yaml`; check the `map_server` log |
| `No path found` | The goal is on a black or grey cell, or it is enclosed. Pick another white cell or reduce `inflation_radius` |
| Path does not pass through a doorway | The passage is narrower than 2 × (`robot_radius` + inflation). Reduce those values |
| The map is only a wedge in front of the start | The PCD was saved with `img_en: 1`. Rebuild it with `img_en: 0` |
| The map is mostly black or grey | Look at the `Ground plane:` line. If the fit is wrong, use `--ground-z` |

## Next steps (real robot or simulation)

To make a robot actually **follow** the path, you also need:

1. **Localization:** publish TF `map → base_link` from FAST-LIVO2 (`/aft_mapped_to_init`).
2. **controller_server** (for example Regulated Pure Pursuit or DWB) to track the path and publish `/cmd_vel`.
3. **bt_navigator** and the behavior server (from `nav2_bringup`) to run the full goal → plan → follow → recovery loop.
4. A robot or a Gazebo simulation that consumes `/cmd_vel`.
