# Source from the extracted ~/nav_ws. No old-PC2 absolute paths or global DDS override.
nav_workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source /opt/ros/humble/setup.bash
source "$nav_workspace/.venv-localization/bin/activate"
export PYTHONNOUSERSITE=1
export OMP_NUM_THREADS=2
export OPENBLAS_NUM_THREADS=2
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export G1_SENSOR_BACKEND="${G1_SENSOR_BACKEND:-livox}"
source "$nav_workspace/install/setup.bash"
unset nav_workspace

# 2026-10-16 simultaneous native IMU / LIO recording: SDK negative yaw turns right.
export G1_YAW_SIGN="${G1_YAW_SIGN:-1.0}"
