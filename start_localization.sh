#!/usr/bin/env bash
set -e
workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source "$workspace/localization_env.sh"
pcd="$workspace/src/FAST_LIO/PCD/scans_static.pcd"
[[ -s "$pcd" ]] || { echo '请先完成建图，保存 scans_static.pcd。' >&2; exit 1; }
bridge=false
publishers=$(timeout 6 ros2 topic info /cloud 2>/dev/null | awk '/Publisher count:/ {print $3}')
if [[ -z "$publishers" || "$publishers" -eq 0 ]]; then bridge=true; fi
exec ros2 launch fast_lio_localization localization_mid360.launch.py \
  start_lidar_bridge:="$bridge" network_interface:=eth0 map:="$pcd" "$@"
