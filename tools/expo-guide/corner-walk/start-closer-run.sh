#!/usr/bin/env bash
set -euo pipefail

if [[ $# != 1 ]]; then
  printf 'Usage: bash %s /path/to/checked-field-bundle\n' "$0" >&2
  exit 2
fi
release=$(cd -- "$(dirname -- "$0")" && pwd)
repo=$(cd -- "$release/../../.." && pwd)
bundle=$(cd -- "$1" && pwd)
workspace="$HOME/g1-humble-20261117-d4911f/nav_ws"
old="$HOME/g1-walk-main-20261125"
image=g1-humble-pc2:f5839eb-20261117
tracker="$repo/src/g1_nav3d/g1_nav3d/path_tracking.py"

(cd "$bundle" && sha256sum --quiet -c bundle.sha256)
test -s "$workspace/localization_env.sh"
test -s "$old/loop-refined-install/local_setup.bash"
test -s "$workspace/diagnostics/guide-expo-20261121-fixed/localization-expo-a1-a2-candidate.pcd"
echo "4a82e9b36e0c38acd1614d460033ae16067d54088498cda259ec6044d285177f  $tracker" | sha256sum --quiet -c -

sudo -v
names=$(sudo -n docker ps --format '{{.Names}}')
if grep -Eq '^(g1-guide|g1-expo|g1-walk-main|g1-repro)' <<<"$names"; then
  echo '已有 G1 导航容器运行。请先结束上一轮并保持机器人停稳。' >&2
  exit 1
fi
sudo -n docker image inspect "$image" >/dev/null

stem="round2-closer-run-$(TZ=Asia/Shanghai date +%Y%m%d-%H%M%S)"
run="$workspace/diagnostics/$stem"
mkdir -- "$run"
printf '%s\n' "$run" >"$bundle/current-run"
printf '运行日志目录 %s\n' "$run"

exec sudo -n docker run --rm --pull never --init -it --network host --shm-size=256m \
  --security-opt no-new-privileges --cap-drop ALL --user 1000:1000 \
  --name g1-expo-corner-walk --env HOME=/home/unitree --env G1_SENSOR_BACKEND=dds \
  --env ROS_DOMAIN_ID=184 --env ROS_LOCALHOST_ONLY=1 --env PYTHONDONTWRITEBYTECODE=1 \
  --mount "type=bind,src=$workspace,dst=/home/unitree/nav_ws,readonly" \
  --mount "type=bind,src=$run,dst=/home/unitree/nav_ws/diagnostics/$stem" \
  --mount "type=bind,src=$old,dst=/home/unitree/walk_main,readonly" \
  --mount "type=bind,src=$bundle,dst=/home/unitree/preflight_bundle,readonly" \
  --mount "type=bind,src=$release,dst=/home/unitree/corner_walk_release,readonly" \
  --mount "type=bind,src=$tracker,dst=/home/unitree/corner_path_tracking.py,readonly" \
  --workdir "/home/unitree/nav_ws/diagnostics/$stem" --entrypoint /bin/bash \
  "$image" /home/unitree/corner_walk_release/inside-setback-run.sh "/home/unitree/nav_ws/diagnostics/$stem"
