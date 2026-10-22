# FAST-LIO-LOCALIZATION — ROS 2 Humble / Python 3

G1 update (2026-10-17): `config/map_height.yaml` is the shared ceiling policy.
The mapping entry point waits for FAST-LIO's shutdown PCD save, then removes
points more than 2.3 m above nearby observed ground. Horizontal ground patches
must connect to the ground near the mapping origin, so roof patches are not
treated as ground; connected ramps and staircases retain their cumulative height.
Low beams, walls, pillars and all retained PCD fields/coordinates are preserved.
This is a ground-relative height filter, not semantic roof recognition; overlapping
storeys require separate maps, consistent with the navigation ground model.
Original PCD bytes are backed up as `*.with_roof.<hash>.pcd`; a checked
`<pcd>.height_filter.json` stores the ground profile and output hash.

`ceiling_filter_enabled: true` in the G1 localization YAML applies that same
profile to the reference map and live scan after the full odom-to-map transform,
before ICP. The initial-guess and matched-scan displays are also filtered.
Source input/removal counts appear in `/localization/status.matching_points`.
The navigation preparation script filters before its map-cache check and rebuilds
both 3D and 2D grids from that same PCD. FAST-LIO's IMU/odometry frontend is unchanged.

This package ports HViktorTsoi/FAST_LIO_LOCALIZATION's two-scale Open3D point-to-point ICP localization to ROS 2. The upstream README is retained as README_ROS1.md. Original C++ FAST-LIO and ROS 1 launch/config files remain for reference, but are not built or installed. The executable LIO frontend comes from the separate `fast_lio` ROS 2 package already in this workspace.

## Dependencies and build

Use Ubuntu 22.04 system Python 3.10, not Conda Python. Install the ROS dependencies through rosdep if missing. Open3D is installed separately in a workspace virtual environment:

```bash
cd /home/zky/nav_ws
source /opt/ros/humble/setup.bash
/usr/bin/python3 -m venv --system-site-packages .venv-localization
touch .venv-localization/COLCON_IGNORE
source .venv-localization/bin/activate
export PYTHONNOUSERSITE=1
python -m pip install -r src/FAST_LIO_LOCALIZATION/requirements.txt
/usr/bin/colcon build --packages-select fast_lio_localization --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

## Run with the existing MID360 frontend

Provide an existing PCD path on the machine running localization. The launch does not start the sensor bridge: `/cloud` and `/imu` must already be available for the existing MID360 FAST-LIO configuration.

```bash
cd /home/zky/nav_ws
source /opt/ros/humble/setup.bash
source .venv-localization/bin/activate
export PYTHONNOUSERSITE=1
source install/setup.bash
ros2 launch fast_lio_localization localization_mid360.launch.py map:=/absolute/path/scans.pcd rviz:=true
```

If FAST-LIO is already running, add `start_fastlio:=false`. For rosbag2 use `use_sim_time:=true` and play with `--clock`. Map writing is disabled for the frontend started by this launch.

In RViz use **2D Pose Estimate** to give a rough position and heading, or provide a full 3D initial pose (x y z yaw pitch roll in radians):

```bash
ros2 run fast_lio_localization publish_initial_pose.py 0 0 0 0 0 0
```

The initial pose refers to `body` in `map`; RViz's 2D estimate supplies z=0. If the map needs a different initial height or roll/pitch, use the CLI. ICP needs an initial guess: it is not a descriptor-based global place search.

## Interfaces and frames

- Inputs: `/cloud_registered` (PointCloud2 in camera_init), `/Odometry` (camera_init -> body), `/initialpose` (body pose in map).
- Outputs: `/global_map` (transient-local PointCloud2), `/submap`, `/cur_scan_in_map`, `/map_to_odom` (Odometry encoding correction), `/localization` (map -> body pose).
- TF: localization publishes **map -> camera_init**; existing FAST-LIO publishes camera_init -> body. No global TF is published until a match is accepted.
- `map_frame`, `odom_frame`, `body_frame`, `scan_topic`, `odom_topic` are launch arguments. Changing names does not transform data: they must match actual input headers.
- `/global_map` is intentionally separate from Nav2's OccupancyGrid `/map`.

The Unitree `lidar_pkg` bridge removes all-zero and non-finite XYZ returns from `/cloud` before publishing. These placeholders otherwise appear as a dense blob at the sensor origin in raw-cloud viewers. It preserves every retained point's bytes, including ring/time, as well as the header and sensor timestamp. It introduces no extra range cut. This cleanup is controlled by the bridge's `filter_invalid_points` parameter (default true); FAST-LIO's configured blind-distance filter remains unchanged.

For ws_slam/Nav2 integration disable AMCL, scan_map_snap and initialpose_to_map_odom when they would also own the global correction. If ws_slam already publishes `odom -> camera_init`, do not add `map -> camera_init` as a second parent. Adapt the correction using the known odom/camera_init transform so only `map -> odom` is published. Likewise account for body/base_footprint extrinsics and planar projection; changing frame labels alone is not sufficient. This local migration does not modify or start robot navigation.

## Parameters and behavior

See config/localization.yaml. Defaults: 0.15 m map voxels, 0.1 m scan voxels, 2 Hz matching, 50 m spherical map crop, full 360-degree FOV, fitness >=0.95 and RMSE <=0.2 m. Initial acquisition uses scales 5 and 1; continuous tracking uses scales 2 and 1. These are starting values; validate on recorded robot data.

Tracking rejects correction steps over 0.15 m in XY, 0.10 m in Z, or 5 degrees in 3D rotation, evaluated at the current synchronized body pose. Accepted corrections are interpolated with alpha=0.35 at that body origin. FAST-LIO's continuous body motion is not smoothed. A new initial pose resets these checks for initial acquisition. `/localization/status` reports acceptance, residuals, correction steps and rejection reasons. The green matched scan uses the same applied correction as TF, including smoothing. Quality describes the raw ICP candidate, not a guarantee of global pose accuracy. Synchronized input and worker results also have a receipt-time freshness check, independent of the sensor/PC clock offset.

Scans and odometry are paired by timestamps (50 ms tolerance). Field names/offsets are read through sensor_msgs_py; original messages and timestamps are not overwritten. A sensor/PC clock offset is logged but does not discard a live synchronized pair, because Unitree clocks can differ from the PC by seconds. PCD is loaded and downsampled once. A single worker runs ICP; new initial poses invalidate in-flight results. Failed matches retain the last correction; `/localization` is composed with new odometry, without claiming probabilistic covariance fusion. Initial pose conversion accounts for nonzero odometry. The full PCD is still read into memory before downsampling, so very large maps require adequate RAM.

## Verification

```bash
OMP_NUM_THREADS=2 python -m unittest discover -s src/FAST_LIO_LOCALIZATION/test -p test_registration.py -v
ROS_DOMAIN_ID=187 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR=/tmp/fastlio-localization-test OMP_NUM_THREADS=2 python -m unittest discover -s src/FAST_LIO_LOCALIZATION/test -p test_ros_pipeline.py -v
```

The synthetic pipeline checks real ROS 2 messages, timestamp synchronization, nonzero-odometry initialization, ICP and fused localization. Real map accuracy, RViz rendering and robot navigation require on-device validation.

For a ceiling-cropped reference PCD, `match_map_height_bounds` excludes scan points
outside the PCD's actual map-frame height range plus `map_height_padding` (0.1 m).
This affects ICP input only and retains the 0.95 fitness threshold. At least 20
points and half the non-ceiling scan must remain; otherwise initialization is rejected.
The bounds come from the loaded PCD, so higher mapped platforms remain usable.

## G1 inverted mounting update

For the G1 MID360 configuration, FAST-LIO initializes its world orientation with `mapping.initial_world_roll: pi` and rotates estimated gravity by the same matrix. Thus new world clouds, odometry and saved PCD are consistently upright; IMU/LiDAR relative extrinsics are unchanged. This is a proper 180-degree X rotation: x stays unchanged, y and z change sign. Do not negate z alone (that would mirror the map).

Existing binary PCD can be converted with `scripts/rotate_pcd_upright.py INPUT OUTPUT`; all fields are preserved and normals/viewpoint are rotated. The tool refuses an existing destination. Convert an original map once only. On PC2 the active scans.pcd has already been converted; its original is in `/home/unitree/nav_ws_backup_upright_20260907/scans_inverted_original.pcd`.

The MID360 localization YAML enables `initial_pose_is_planar`, with `initial_roll: pi`, `initial_pitch: 0`, `initial_z: 0`. RViz's top-down view provides XY and yaw; the node supplies the sensor body's inverted roll and its height in the map coordinate system. initial_z=0 assumes the current IMU is at the height used when recording the map's origin, not at floor height. For stairs/different heights change `initial_z` in the YAML and restart. For a full 6-DoF pose bypass the planar adapter by remapping the CLI tool:

```bash
ros2 run fast_lio_localization publish_initial_pose.py X Y Z YAW PITCH ROLL --ros-args -r /initialpose:=/initialpose_3d
```

Orange `/scan_match_preview` shows the guessed scan before ICP acceptance; green `/cur_scan_in_map` shows the accepted result. Warnings now identify missing synchronized input or stale timestamps. PC2's start_localization.sh starts lidar_pkg by default; if a bridge already runs, pass `start_lidar_bridge:=false`. The generic launch keeps this optional argument false so externally supplied sensors/bags still work.
