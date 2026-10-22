#!/usr/bin/env bash
# Installs/builds only. Does not start drivers, navigation or robot movement.
set -eo pipefail
workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
cd "$workspace"
if [[ "${1:-}" == --check ]]; then
  /usr/bin/python3 verify_bundle.py
  exit
fi
if [[ $# -gt 0 ]]; then
  echo '用法：bash deploy_g1.sh [--check]' >&2
  exit 2
fi
source /etc/os-release
if [[ "$ID" != ubuntu || "$VERSION_ID" != 22.04 || "$(uname -m)" != aarch64 ]]; then
  echo '目标环境必须是 Ubuntu 22.04 ARM64（G1 PC2）和 ROS 2 Humble。' >&2
  exit 1
fi
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo '请先在目标 G1 安装 ROS 2 Humble；本脚本不会更换系统或 ROS 发行版。' >&2
  exit 1
fi
if [[ "$(realpath "$workspace")" != "$(realpath -m "$HOME/nav_ws")" ]]; then
  echo '请将压缩包解压为 ~/nav_ws，再执行本脚本（启动配置采用此目录）。' >&2
  exit 1
fi
/usr/bin/python3 verify_bundle.py
if [[ -e install || -e build ]]; then
  echo '请使用全新解压目录；已有 build/install 应先备份，再重新部署。' >&2
  exit 1
fi
sudo apt-get update
sudo apt-get install -y build-essential cmake pkg-config rsync \
  python3-colcon-common-extensions python3-venv python3-pip python3-pytest \
  python3-numpy python3-scipy python3-yaml python3-pil python3-opencv python3-tk \
  python3-pandas python3-matplotlib python3-sklearn python3-ipywidgets python3-nbformat \
  libeigen3-dev libpcl-dev nlohmann-json3-dev qtbase5-dev ffmpeg \
  libspeexdsp1 libwebrtc-audio-processing1 \
  ros-humble-rviz2 ros-humble-ament-cmake-python \
  ros-humble-rosidl-default-generators ros-humble-pcl-conversions \
  ros-humble-pcl-ros ros-humble-rclcpp-components \
  ros-humble-sensor-msgs-py ros-humble-message-filters \
  ros-humble-tf2-geometry-msgs ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-nav2-mppi-controller ros-humble-nav2-smoother \
  ros-humble-nav2-velocity-smoother ros-humble-rosbag2 \
  ros-humble-rmw-fastrtps-cpp

sdk_root="$workspace/dependencies/unitree_sdk2"
sdk_prefix="$workspace/.deps/unitree_sdk2_install"
cmake -S "$sdk_root" -B "$workspace/.deps/sdk_build" \
  -DBUILD_EXAMPLES=OFF -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$sdk_prefix"
cmake --build "$workspace/.deps/sdk_build" --parallel 2
cmake --install "$workspace/.deps/sdk_build"

/usr/bin/python3 -m venv --system-site-packages "$workspace/.venv-localization"
PYTHONNOUSERSITE=1 "$workspace/.venv-localization/bin/python" -m pip install \
  --find-links "$workspace/dependencies/wheels" \
  -r "$workspace/dependencies/requirements-g1.txt"
source /opt/ros/humble/setup.bash
export PYTHONNOUSERSITE=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# Colcon uses system Python. Runtime localization uses the venv via env shebang.
/usr/bin/colcon build --base-paths src --symlink-install --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
  -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3 \
  -Dunitree_sdk2_DIR="$sdk_prefix/lib/cmake/unitree_sdk2" \
  -DUNITREE_SDK2_ROOT="$sdk_root" -DROS_EDITION=ROS2 \
  -DLIVOX_LIDAR_SDK_LIBRARY="$workspace/dependencies/livox_sdk_arm64/lib/liblivox_lidar_sdk_shared.so" \
  -DLIVOX_LIDAR_SDK_INCLUDE_DIR="$workspace/dependencies/livox_sdk_arm64/include"
source "$workspace/localization_env.sh"
python3 -c 'import rclpy, numpy, scipy, open3d; print("Python/Open3D imports OK")'
for package in fast_lio lidar_pkg fast_lio_localization g1_nav g1_nav3d g1_nav3d_rviz g1_velocity_bridge livox_ros_driver2; do
  ros2 pkg prefix "$package"
done
# --show-args only parses the launch description; no nodes are started.
ros2 launch g1_nav3d mapping_ui.launch.py --show-args >/dev/null
ros2 launch g1_nav3d navigation_ui.launch.py --show-args >/dev/null
echo '部署与编译完成；未启动机器人。建图和导航指令见 部署说明.md。'
