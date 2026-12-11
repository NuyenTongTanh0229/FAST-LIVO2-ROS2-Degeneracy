# Newer College 2021: configuration details

This page explains where the numbers in `config/NewerCollege2021.yaml` and
`config/camera_NewerCollege2021.yaml` come from, which parameters matter, and how to adapt them.
For installation and the basic run, see the [main README](../README.md).

## Sensor setup (Multi-Camera extension, 2021)

| Sensor | ROS topic | Rate | Used |
|---|---|---|---|
| Ouster OS0-128 point cloud | `/os_cloud_node/points` (frame `os_sensor`) | 10 Hz | ✅ LiDAR |
| Ouster internal IMU (ICM-20948) | `/os_cloud_node/imu` | 100 Hz | – |
| Alphasense IMU (BMI085) | `/alphasense_driver_ros/imu` | 200 Hz | ✅ IMU |
| Alphasense cam0 (front-right, mono, 720×540) | `/alphasense_driver_ros/cam0/compressed` | ~30 Hz | ✅ camera |
| Alphasense cam1/3/4 | `/alphasense_driver_ros/cam{1,3,4}/compressed` | ~30 Hz | – |

The Alphasense IMU is used because it has a higher rate and is calibrated jointly with the cameras by Kalibr.

Point cloud fields: `x y z intensity t reflectivity ring ambient range`, where `t` is the
per-point time offset in ns (0–100 ms). This matches the `ouster_ros::Point` struct used by
`preprocess.lidar_type: 3`.

## Calibration sources

The calibration files ship with the dataset, in the small zip parts of `2021-ouster-os0-128-alphasense`:

```bash
cd data
for z in 2021-ouster-os0-128-alphasense-*.zip; do unzip -o -q "$z" -x '*.pdf'; done
ls "2021-ouster-os0-128-alphasense/collection 3 - maths institute/cam_calibration/cam0-1/"
```

| Quantity | Source |
|---|---|
| cam0 intrinsics, distortion, `T_cam0_imu`, `timeshift_cam_imu` | Kalibr: `collection 3 - maths institute/cam_calibration/cam0-1/camchain-imucam-2021-03-31-15-56-22-cam0-1.yaml` |
| Alphasense IMU ← Ouster IMU (`os_imu`) | `os_imu_joint` in [ori-drs/halo_description `alphasense.urdf.xacro`](https://github.com/ori-drs/halo_description), which the authors note was obtained from Kalibr |
| `os_imu` → `os_sensor` | Ouster datasheet: translation `[0.006253, -0.011775, 0.007645]` m, no rotation |

### Derived extrinsics

FAST-LIVO2 expects:

- `extrinsic_T/R` = **T_imu_lidar**: maps a point in the LiDAR frame (`os_sensor`) into the IMU frame.
- `Rcl/Pcl` = **T_cam_lidar**: maps a point in the LiDAR frame into the camera frame.

```
T_imu_lidar = T_imu_osimu · inv(T_ossensor_osimu)
T_cam_lidar = T_cam0_imu  · T_imu_lidar
```

Result (Collection 3):

```yaml
extrinsic_T: [-0.05710, -0.03233, -0.03311]
extrinsic_R: [ 0.999945, -0.004891,  0.009238,
              -0.004830, -0.999967, -0.006607,
               0.009270,  0.006562, -0.999936]
Rcl: [-0.005961, -0.999982,  0.000003,
       0.001431, -0.000012, -0.999999,
       0.999981, -0.005961,  0.001431]
Pcl: [-0.07902, -0.02338, -0.10360]
```

Sanity checks:

- The URDF camera pose and the Kalibr camera pose agree to within 4 mm.
- Rotating the Ouster IMU readings by `extrinsic_R` (≈ 180° about x) reproduces the Alphasense IMU readings in the bag, for both acceleration and angular rate.

### Camera model

Kalibr's `pinhole` + `equidistant` model maps to vikit's `EquidistantCamera`:

```yaml
camera:
  model: EquidistantCamera
  width: 720
  height: 540
  fx: 353.835  fy: 353.081  cx: 354.960  cy: 261.966
  k1: -0.039086  k2: -0.008365  k3: 0.006865  k4: -0.002233
```

The camera parameters must be passed **to the `laserMapping` node** under the `camera.` namespace.
The launch file loads both YAML files into that node.

### Other collections

Collections 1 and 2 (Newer College quad, park, cloister, ...) were calibrated separately. To adapt the configuration:

1. Copy the intrinsics and `T_cam_imu` from `collection N/cam_calibration/cam0-1/*camchain-imucam.yaml`.
2. Recompute `Rcl/Pcl` with the formula above. `extrinsic_T/R` (LiDAR ↔ IMU) can stay the same.
3. Collection 4 (underground mine) uses the same calibration as Collection 3.

## Key parameters

| Parameter | Value | Why |
|---|---|---|
| `common.enable_image_processing` | `true` | subscribe to `CompressedImage` (JPEG decoding inside the node) |
| `preprocess.lidar_type` | `3` | Ouster point format |
| `preprocess.scan_line` | `128` | OS0-128 |
| `preprocess.blind` | `1.0` | drop points within 1 m (the operator carrying the device) |
| `preprocess.point_filter_num` | `4` | 131k points per scan is more than needed |
| `preprocess.filter_size_surf` | `0.2` | voxel downsampling of each scan |
| `lio.voxel_size` | `0.5` | voxel map resolution |
| `time_offset.img_time_offset` | `0.0018` | Kalibr `timeshift_cam_imu` |
| `uav.gravity_align_en` | `true` | rotate `camera_init` so that z points up |
| `imu.imu_int_frame` | `30` | IMU samples used for initialisation (see tips) |
| `pcd_save.pcd_save_en` | `true` | write `Log/PCD/*.pcd` on shutdown |
| `pcd_save.filter_size_pcd` | `0.05` | leaf size of `all_downsampled_points.pcd` |

## Tips

- **Tilted world frame on `math-hard`.** Gravity is estimated from the first `imu_int_frame` IMU
  samples (0.15 s at 200 Hz). This sequence starts in motion, so `camera_init` ends up tilted by
  about 6–8°. Increasing `imu.imu_int_frame` (for example to `200`, i.e. 1 s) averages out more
  of the motion. `scripts/pcd_to_map.py` already compensates for the tilt by fitting the ground plane.
- **Map coverage.** With `img_en: 1`, only points visible in cam0 are coloured and saved. For a
  360° map, set `img_en: 0`.
- **Shutdown.** The PCD is written when the node exits. `mapping_newer_college.launch.py` gives
  the node 120 s before escalating to SIGTERM, so large maps have time to be written.
- **Timestamps.** `/aft_mapped_to_init` carries sensor time, which makes it suitable for evaluation.
  TF and point clouds carry wall time, so RViz works without `use_sim_time`.
- **Disk usage.** Raw Newer College bags are 2–11 GB. After `--include-topic` filtering, a 51 s bag
  is about 3 GB. Keep `data/` out of git (it is in `.gitignore`).
