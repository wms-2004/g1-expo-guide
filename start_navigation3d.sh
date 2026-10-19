#!/usr/bin/env bash
set -e
workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
exec 9>"$workspace/.navigation3d.lock"
if ! flock -n 9; then
  echo '三维导航已在运行，保留当前定位和窗口；请勿重复启动。'
  exit 0
fi
source "$workspace/localization_env.sh"
nodes=$(timeout 6 ros2 node list 2>/dev/null || true)
if echo "$nodes" | grep -q '^/nav3d_planner$'; then
  echo '检测到已有导航规划器，保留当前窗口；如需重启，请先停止现有导航。'
  exit 0
fi
bash "$workspace/prepare_navigation_map.sh"
start_localization=true
if echo "$nodes" | grep -q '^/global_localization$'; then
  start_localization=false
fi
bridge=false
cloud_publishers=$(timeout 6 ros2 topic info /cloud 2>/dev/null | awk '/Publisher count:/ {print $3}')
if [ -z "$cloud_publishers" ] || [ "$cloud_publishers" -eq 0 ]; then
  bridge=true
fi
velocity_bridge=true
if echo "$nodes" | grep -q '^/nav_velocity_bridge$'; then
  echo '检测到独立速度桥：请先在它的终端按 Ctrl+C，再启动统一导航。' >&2
  exit 1
fi
exec 8>"$workspace/.velocity_bridge.lock"
if ! flock -n 8; then
  echo '速度桥已被另一个进程使用，请先停止该进程。' >&2
  exit 1
fi
exec ros2 launch g1_nav3d navigation_ui.launch.py \
  map:="$workspace/maps/scans_static_terrain3d.yaml" \
  pcd:="$workspace/src/FAST_LIO/PCD/scans_static.pcd" \
  start_localization:="$start_localization" start_lidar_bridge:="$bridge" \
  start_velocity_bridge:="$velocity_bridge" \
  dry_run:=false auto_enable_motion:=true prepare_walkrun_on_enable:=false \
  cmd_vel_topic:=/cmd_vel_preview "$@"
