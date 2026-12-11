<<<<<<< HEAD
# FAST-LIVO2-ROS2-Degeneracy
slam  lidar-slam  lidar-inertial-odometry  visual-inertial-odometry  sensor-fusion  ros2  ros2-humble  nav2  path-planning  occupancy-grid  point-cloud  newer-college-dataset  fast-livo2
=======
# FAST-LIVO2 on ROS 2 Humble: Newer College Dataset + Nav2 Path Planning

This repository runs **[FAST-LIVO2](https://github.com/hku-mars/FAST-LIVO2)** (fast, direct
LiDAR-inertial-visual odometry) on **ROS 2 Humble**, configured for the
**[Newer College Dataset](https://ori-drs.github.io/newer-college-dataset/)** (2021 Multi-Camera
extension: Ouster OS0-128 + Sevensense Alphasense). It also shows how to use the resulting map for
**path planning with Nav2**.

What this fork adds on top of the ROS 2 port:

- Ready-to-use configuration for Newer College 2021 (OS0-128 LiDAR, Alphasense IMU, cam0 compressed images), with extrinsics derived from the official Kalibr calibration.
- A one-shot dependency installer (`scripts/install_deps.sh`).
- `scripts/pcd_to_map.py`: converts the FAST-LIVO2 point-cloud map into a Nav2 occupancy grid. It fits a ground plane, so the grid is correct even when the SLAM frame is slightly tilted.
- A Nav2 planning-only setup: map server, A* planner and RViz goal clicking.
- `scripts/evaluate_trajectory.py`: ATE evaluation against the dataset ground truth.
- Fixes: workspace-independent vikit linking, sensor-time stamps on `/aft_mapped_to_init`, and enough shutdown time for the PCD map to be written.

---

## Contents

1. [Results](#1-results)
2. [Tested system configuration](#2-tested-system-configuration)
3. [Repository layout](#3-repository-layout)
4. [Installation](#4-installation)
5. [Dataset preparation](#5-dataset-preparation)
6. [Running SLAM](#6-running-slam)
7. [Evaluation against ground truth](#7-evaluation-against-ground-truth)
8. [Path planning with Nav2](#8-path-planning-with-nav2)
9. [Other datasets (upstream configurations)](#9-other-datasets-upstream-configurations)
10. [Troubleshooting](#10-troubleshooting)
11. [Acknowledgments, citation and license](#11-acknowledgments-citation-and-license)

---

## 1. Results

Sequence: **Newer College 2021, Collection 3 (Maths Institute), `math-hard`**. This is a 51 s handheld
recording with fast, shaky motion around the Maths Institute courtyard.
Sensors used: Ouster OS0-128 (10 Hz), Alphasense BMI085 IMU (200 Hz) and Alphasense cam0 (monochrome, 720×540, ~30 Hz).

### Live mapping in RViz

<p align="center"><img src="docs/images/rviz_live_math_hard.png" width="80%"></p>

### Reconstructed map (top view)

The map on the left is coloured by height above ground and shows the SLAM trajectory in white.
The map on the right is coloured by the intensity of the camera image projected onto the LiDAR points.

<p align="center"><img src="docs/images/map_math_hard.png" width="100%"></p>

> When the camera is enabled (`img_en: 1`), the saved PCD contains only points that fall inside the
> camera field of view (~126°). Use `img_en: 0` to save a full 360° LiDAR map (for example, for navigation).

### Occupancy grid for Nav2

The grid below was produced by `scripts/pcd_to_map.py` from the map above.
White cells are free, black cells are obstacles between 0.25 m and 1.6 m above ground, and grey cells are unknown.

<p align="center"><img src="docs/images/occupancy_math_hard.png" width="60%"></p>

### Runtime

| Metric (math-hard, LiDAR + IMU + camera) | Value |
|---|---|
| Mean processing time per update (LIO + VIO) | ~13 ms |
| Median / 95th percentile | 5 ms / 46 ms |
| Real-time factor | > 1 (keeps up with 10 Hz LiDAR + 30 Hz camera) |

Measured on the machine in [Section 2](#2-tested-system-configuration) from the
`Current Total Time` log of `fastlivo_mapping`.

### Trajectory accuracy

Run [Section 7](#7-evaluation-against-ground-truth) to generate `docs/images/trajectory_math_hard.png`
and the ATE numbers for your run.
<!-- After running Section 7, show the figure here:
<p align="center"><img src="docs/images/trajectory_math_hard.png" width="100%"></p>
-->

> **Note on `math-hard`:** the sequence starts while the sensor is already moving. FAST-LIVO2
> estimates gravity from the first `imu_int_frame` IMU samples, so the world frame `camera_init`
> can end up tilted by a few degrees (about 6–8° in our runs). This does not affect the
> SE(3)-aligned ATE, and `pcd_to_map.py` compensates for it by fitting the ground plane.

---

## 2. Tested system configuration

| Component | Version / model |
|---|---|
| OS | Ubuntu 22.04.5 LTS (x86_64) |
| ROS | ROS 2 Humble (desktop) |
| CPU | Intel Core Ultra 9 275HX (24 threads) |
| RAM | 32 GB (≥ 16 GB recommended; the full map is kept in memory until shutdown) |
| GPU | Not required (FAST-LIVO2 runs on the CPU) |
| Compiler / CMake | GCC 11.4.0 / CMake 3.22.1 |
| Eigen / PCL / OpenCV | 3.4.0 / 1.12.1 / 4.5.4 (Ubuntu packages) |
| Sophus | 1.22.10 (built from source) |
| fmt | 8.1.1 (Ubuntu package) |
| Nav2 | ros-humble-navigation2 1.1.x |
| Disk | ~3 GB per converted ROS 2 bag (the raw Newer College bags are 2–11 GB each) |

---

## 3. Repository layout

```
config/
  NewerCollege2021.yaml          # FAST-LIVO2 parameters: topics, extrinsics, LIO/VIO settings
  camera_NewerCollege2021.yaml   # Alphasense cam0 intrinsics (pinhole-equidistant)
  nav2_planner.yaml              # Nav2 map_server / planner_server / costmap parameters
  ...                            # upstream configs (Avia, MARS-LVIG, NTU-VIRAL, ...)
launch/
  mapping_newer_college.launch.py   # FAST-LIVO2 + RViz for Newer College 2021
  path_planning.launch.py           # Nav2 planning on a FAST-LIVO2 map
rviz_cfg/
  fast_livo2.rviz, path_planning.rviz
scripts/
  install_deps.sh                # installs all dependencies and builds the workspace
  pcd_to_map.py                  # PCD map -> Nav2 occupancy grid (map.pgm + map.yaml)
  nav2_goal_planner.py           # RViz start/goal clicks -> Nav2 ComputePathToPose
  evaluate_trajectory.py         # ATE vs ground truth + plot
docs/
  newer_college.md               # calibration details, parameters, tips
  path_planning.md               # detailed Nav2 guide
  images/                        # figures used in this README
src/, include/                   # FAST-LIVO2 source code
data/   (git-ignored)            # put dataset bags here
maps/   (git-ignored)            # generated occupancy grids
Log/PCD (git-ignored)            # saved point-cloud maps
```

---

## 4. Installation

> ⚠️ **Deactivate conda before building or running anything** (`conda deactivate`).
> If a conda environment is active, CMake picks up conda's libraries (for example fmt 12) instead of
> the system ones, and the build fails in confusing ways. To stop conda from activating automatically:
> `conda config --set auto_activate_base false`.

### 4.0 Prerequisites

- Ubuntu 22.04 with **ROS 2 Humble** installed ([instructions](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)).
- `sudo` access.

### 4.1 Quick install (recommended)

```bash
git clone <your-fork-url> ~/code/FAST-LIVO2-ROS2
cd ~/code/FAST-LIVO2-ROS2
conda deactivate 2>/dev/null || true
./scripts/install_deps.sh            # workspace defaults to ~/fast_ws
```

The script does the following:

1. Installs the APT packages: PCL, OpenCV, Eigen, fmt, `pcl_ros`, `cv_bridge`, `image_transport`, Nav2 and `pcl-tools`.
2. Installs `rosbags` with pip, for bag conversion and evaluation.
3. Builds and installs **Sophus 1.22.10** and **Livox-SDK2** from source.
4. Creates `~/fast_ws/src` containing `vikit_common`, `vikit_ros` ([fisheye-enabled fork](https://github.com/Rhymer-Lcy/rpg_vikit_ros2_fisheye)), `livox_ros_driver2` and a symlink to this repository.
5. Builds the whole workspace through `livox_ros_driver2/build.sh humble`.

### 4.2 Manual install

<details>
<summary>Step-by-step commands (same as the script)</summary>

```bash
conda deactivate
sudo apt install -y libeigen3-dev libpcl-dev libopencv-dev libfmt-dev pcl-tools \
  ros-humble-pcl-ros ros-humble-cv-bridge ros-humble-image-transport \
  ros-humble-image-transport-plugins ros-humble-navigation2 ros-humble-nav2-bringup
pip install rosbags

# Sophus 1.22.10
git clone https://github.com/strasdat/Sophus.git -b 1.22.10 ~/fast_deps/Sophus
cd ~/fast_deps/Sophus && mkdir -p build && cd build
cmake .. -DBUILD_SOPHUS_TESTS=OFF -DBUILD_SOPHUS_EXAMPLES=OFF
make -j$(nproc) && sudo make install
grep fmt /usr/local/share/sophus/cmake/SophusConfig.cmake   # must show 8.1.1, not 12.x

# Livox-SDK2 (required by livox_ros_driver2, whose CustomMsg FAST-LIVO2 links against)
git clone https://github.com/Livox-SDK/Livox-SDK2.git ~/fast_deps/Livox-SDK2
cd ~/fast_deps/Livox-SDK2 && mkdir -p build && cd build
cmake .. && make -j$(nproc) && sudo make install

# Workspace
mkdir -p ~/fast_ws/src
git clone https://github.com/Rhymer-Lcy/rpg_vikit_ros2_fisheye.git ~/fast_deps/rpg_vikit_ros2_fisheye
cp -r ~/fast_deps/rpg_vikit_ros2_fisheye/{vikit_common,vikit_ros} ~/fast_ws/src/
git clone https://github.com/Livox-SDK/livox_ros_driver2.git ~/fast_ws/src/livox_ros_driver2
ln -s ~/code/FAST-LIVO2-ROS2 ~/fast_ws/src/FAST-LIVO2-ROS2

# Build (livox_ros_driver2 cannot be built by plain colcon; its script builds the whole workspace)
source /opt/ros/humble/setup.bash
cd ~/fast_ws/src/livox_ros_driver2 && ./build.sh humble
```
</details>

### 4.3 Rebuilding after changes

```bash
cd ~/fast_ws
colcon build --symlink-install --packages-select fast_livo --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### 4.4 Environment (every new terminal)

```bash
conda deactivate                       # if you use conda
source /opt/ros/humble/setup.bash
source ~/fast_ws/install/setup.bash
```

Check the build:

```bash
ros2 pkg list | grep -E "fast_livo|vikit|livox"
```

---

## 5. Dataset preparation

### 5.1 Download

Request access on the [Newer College download page](https://ori-drs.github.io/newer-college-dataset/download/).
For the 2021 Multi-Camera data you need:

| What | File(s) | Used for |
|---|---|---|
| Sensor bag | for example `2021-04-07-14-02-18_1-math-hard.bag` (Collection 3, Maths Institute) | SLAM input |
| Calibration and ground truth | the `2021-ouster-os0-128-alphasense` folder (calibration YAMLs, `ground_truth/tum_format/*.csv`) | extrinsics and evaluation |

Put everything under `data/` (git-ignored). A usable 2021 bag must contain:

```
/os_cloud_node/points                   sensor_msgs/PointCloud2     10 Hz
/alphasense_driver_ros/imu              sensor_msgs/Imu            200 Hz
/alphasense_driver_ros/cam0/compressed  sensor_msgs/CompressedImage ~30 Hz
```

Bags that contain only cameras and IMU (`*-cam0-1.bag`, `*-1m.bag`, `*-2m.bag`) are calibration recordings and cannot be used for SLAM.
The 2020 `rooster_*` bags (OS1-64 + RealSense) need a different configuration, which is not included.

### 5.2 Convert ROS 1 → ROS 2

```bash
cd ~/code/FAST-LIVO2-ROS2/data
rosbags-convert \
  --src 2021-04-07-14-02-18_1-math-hard-003.bag \
  --dst math-hard-003 \
  --dst-version 8 --dst-typestore ros2_humble \
  --include-topic /os_cloud_node/points /os_cloud_node/imu \
                  /alphasense_driver_ros/imu /alphasense_driver_ros/cam0/compressed
ros2 bag info math-hard-003
```

- Recent `rosbags` releases write only bag version 8 or 9. Humble reads version 8 without problems.
- `--include-topic` drops the raw packets and the unused cameras, which roughly halves the bag size.

### 5.3 Calibration

The values in `config/*NewerCollege2021.yaml` already come from the official calibration of
**Collection 3 (Maths Institute)**. For the derivation, and for how to adapt the files to other
collections, see [docs/newer_college.md](docs/newer_college.md).

---

## 6. Running SLAM

Use three terminals, and set up the environment from [Section 4.4](#44-environment-every-new-terminal) in each one.

```bash
# Terminal 1 – FAST-LIVO2 + RViz (wait until RViz is open)
ros2 launch fast_livo mapping_newer_college.launch.py use_rviz:=True

# Terminal 2 – record the trajectory (optional, needed for Section 7)
cd ~/code/FAST-LIVO2-ROS2/Log
ros2 bag record -o odom_math_hard /aft_mapped_to_init

# Terminal 3 – play the data
ros2 bag play ~/code/FAST-LIVO2-ROS2/data/math-hard-003
```

In RViz (fixed frame `camera_init`), `/cloud_registered` shows the coloured map and `/path` shows the trajectory.

When the bag has finished:

1. Press **Ctrl+C** in terminal 2.
2. Press **Ctrl+C** in terminal 1 and wait for the green lines `... saved to: .../Log/PCD/all_raw_points.pcd` and `.../all_downsampled_points.pcd`.

To view the saved map:

```bash
pcl_viewer ~/code/FAST-LIVO2-ROS2/Log/PCD/all_downsampled_points.pcd
```

Useful switches in `config/NewerCollege2021.yaml`:

| Parameter | Effect |
|---|---|
| `common.img_en: 0` | LiDAR + IMU only (LIO). The saved PCD then covers 360°. |
| `common.img_en: 1` | LiDAR + IMU + camera (LIVO, the default) |
| `pcd_save.pcd_save_en` | save the map on shutdown |
| `preprocess.point_filter_num` | keep 1 of N points (OS0-128 produces 131k points per scan) |

> Run only **one** `mapping_newer_college.launch.py` at a time. Two instances subscribe to the same
> topics and publish the same outputs.

---

## 7. Evaluation against ground truth

This fork stamps `/aft_mapped_to_init` with the **sensor time** of each state, so the recorded
trajectory can be matched directly with the ground truth.

```bash
cd ~/code/FAST-LIVO2-ROS2
python3 scripts/evaluate_trajectory.py Log/odom_math_hard \
  "data/2021-ouster-os0-128-alphasense/collection 3 - maths institute/ground_truth/tum_format/gt_math_hard.csv" \
  --title "Newer College 2021 - math-hard" \
  -o docs/images/trajectory_math_hard.png --save-tum Log/math_hard.tum
```

The script reports matched poses, trajectory length, ATE RMSE / mean / median / max, and drift, and saves the plot.
It aligns the estimate with an SE(3) Umeyama fit (no scale).
The ground truth is expressed in the device `base` frame, while FAST-LIVO2 reports the IMU frame,
so a constant lever arm of a few centimetres remains.

The `Log/math_hard.tum` file can also be used with [evo](https://github.com/MichaelGrupp/evo):
`evo_ape tum <gt.csv> Log/math_hard.tum -a --plot`.

---

## 8. Path planning with Nav2

This section covers planning only. Newer College is a handheld dataset, so there is no robot to drive.

```
FAST-LIVO2 ──► PCD map ──► pcd_to_map.py ──► map.pgm/.yaml ──► Nav2 map_server
                                                                   │
                     RViz "2D Goal Pose" ──► nav2_goal_planner ──► planner_server (A*) ──► /plan
```

```bash
# 1) Build a 360° map: set img_en: 0, run Section 6, Ctrl+C to save the PCD
# 2) Convert it to an occupancy grid
cd ~/code/FAST-LIVO2-ROS2
python3 scripts/pcd_to_map.py Log/PCD/all_downsampled_points.pcd -o maps/math_hard
# 3) Start Nav2 + RViz (the map path must be absolute)
ros2 launch fast_livo path_planning.launch.py map:=$HOME/code/FAST-LIVO2-ROS2/maps/math_hard.yaml
# 4) In RViz: "2D Goal Pose" -> click on a white cell -> the green path appears
#    (optional) "2D Pose Estimate" sets the start, which defaults to the SLAM start (0, 0)
```

The full guide covers how the occupancy grid is built, every parameter, how to switch planners
(NavFn / Smac), CLI goals and next steps towards a real robot: [docs/path_planning.md](docs/path_planning.md).

---

## 9. Other datasets (upstream configurations)

The upstream configurations are kept:

| Launch file | Dataset / sensor |
|---|---|
| `mapping_aviz.launch.py` | [FAST-LIVO2-Dataset](https://connecthkuhk-my.sharepoint.com/:f:/g/personal/zhengcr_connect_hku_hk/ErdFNQtjMxZOorYKDTtK4ugBkogXfq1OfDm90GECouuIQA?e=KngY9Z) (Livox Avia) |
| `mapping_aviz_metacamedu.launch.py` | MID360 + fisheye camera |
| `mapping_avia_marslvig.launch.py` | [MARS-LVIG](https://mars.hku.hk/dataset.html) |
| `mapping_ouster_ntu.launch.py` | NTU-VIRAL |

Livox bags must be retyped after conversion. In `metadata.yaml`, change
`livox_ros_driver/msg/CustomMsg` to `livox_ros_driver2/msg/CustomMsg`. Then run:

```bash
ros2 launch fast_livo mapping_aviz.launch.py use_rviz:=True
ros2 bag play -p Retail_Street        # space bar = play/pause
```

---

## 10. Troubleshooting

| Symptom | Fix |
|---|---|
| `Could not find ... "fmt" ... version "12.1.0"` | Sophus was built while conda was active. Run `conda deactivate`, `rm -rf build` in Sophus, then rebuild and reinstall it |
| `No rule to make target '.../install/vikit_common/lib/libvikit_common.so'` | Use this repository's `CMakeLists.txt` (it links vikit through `${vikit_common_DIR}`) |
| `livox_ros_driver2` does not build with `colcon build` | Install Livox-SDK2, then run `./build.sh humble` inside `livox_ros_driver2` |
| `ignoring unknown package 'fast_livo'` | Run `colcon build` from the workspace root (`~/fast_ws`), not from `src/...` |
| `Package 'fast_livo' not found` | Run `source ~/fast_ws/install/setup.bash` |
| `Unsupported rosbag2 writer version 5` | Use `--dst-version 8` |
| RViz stays black | The bag has not been played yet, or it was played before the launch started. Play it again |
| `Output folder 'odom_...' already exists` | Delete the old folder or use a new name |
| No PCD after Ctrl+C | Run only one launch, wait for the `saved to` lines, and make sure `Log/PCD/` exists |
| Occupancy grid is mostly black or grey | Check the `Ground plane:` line printed by `pcd_to_map.py`, or force `--ground-z` |

More tips: [docs/newer_college.md](docs/newer_college.md#tips) and [docs/path_planning.md](docs/path_planning.md#troubleshooting).

---

## 11. Acknowledgments, citation and license

- **FAST-LIVO2:** Chunran Zheng et al., HKU MARS Lab. [Code](https://github.com/hku-mars/FAST-LIVO2) · [Paper (T-RO 2024)](https://arxiv.org/abs/2408.14035)
- **ROS 2 Humble port:** [Robotic-Developer-Road/FAST-LIVO2 (humble)](https://github.com/Robotic-Developer-Road/FAST-LIVO2/tree/humble), [Rhymer-Lcy/FAST-LIVO2-ROS2-MID360-Fisheye](https://github.com/Rhymer-Lcy/FAST-LIVO2-ROS2-MID360-Fisheye) and [v4rl-ucy/FAST-LIVO2-ROS2](https://github.com/v4rl-ucy/FAST-LIVO2-ROS2)
- **vikit (fisheye fork):** [Rhymer-Lcy/rpg_vikit_ros2_fisheye](https://github.com/Rhymer-Lcy/rpg_vikit_ros2_fisheye)
- **Nav2:** [ros-navigation/navigation2](https://github.com/ros-navigation/navigation2)
- **Newer College Dataset:** University of Oxford, Dynamic Robot Systems Group (ori-drs)

If you use the dataset, please cite:

```bibtex
@inproceedings{ramezani2020newer,
  title     = {The Newer College Dataset: Handheld {LiDAR}, Inertial and Vision with Ground Truth},
  author    = {Ramezani, Milad and Wang, Yiduo and Camurri, Marco and Wisth, David and Mattamala, Matias and Fallon, Maurice},
  booktitle = {IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)},
  year      = {2020}
}
@article{zhang2021multicamera,
  title   = {Multi-Camera {LiDAR} Inertial Extension to the Newer College Dataset},
  author  = {Zhang, Lintong and Camurri, Marco and Wisth, David and Fallon, Maurice},
  journal = {arXiv preprint arXiv:2112.08854},
  year    = {2021}
}
@article{zheng2024fastlivo2,
  title   = {{FAST-LIVO2}: Fast, Direct {LiDAR}-Inertial-Visual Odometry},
  author  = {Zheng, Chunran and others},
  journal = {IEEE Transactions on Robotics},
  year    = {2024}
}
```

**License:** GPLv2, inherited from FAST-LIVO2 (see [LICENSE](LICENSE)). For commercial use of
FAST-LIVO2, contact the original authors.
>>>>>>> fd34663 (1st ver)
