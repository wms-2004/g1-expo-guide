#!/usr/bin/env bash
set -e
workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source "$workspace/localization_env.sh"
nodes=$(timeout 6 ros2 node list 2>/dev/null || true)
if echo "$nodes" | grep -Eq '^/(global_localization|nav3d_planner|laserMapping)$'; then
  echo '请先在现有建图/导航终端按 Ctrl+C。' >&2
  exit 1
fi
exec 7>"$workspace/.mapping.lock"
flock -n 7 || { echo '建图已在运行。'; exit 0; }
pcd="$workspace/src/FAST_LIO/PCD/scans_static.pcd"
if [ -f "$pcd" ]; then
  cp "$pcd" "${pcd%.pcd}_$(date +%Y%m%d_%H%M%S).pcd"
fi
exec /usr/bin/python3 "$workspace/src/g1_nav3d/tools/mapping_session.py" \
  --pcd "$pcd" --config "$workspace/src/FAST_LIO_LOCALIZATION/config/map_height.yaml" \
  -- ros2 launch g1_nav3d mapping_ui.launch.py "$@"
