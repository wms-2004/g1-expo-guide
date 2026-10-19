#!/usr/bin/env bash
set -e
workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
exec 8>"$workspace/.velocity_bridge.lock"
if ! flock -n 8; then
  echo '速度桥已在运行，请勿重复启动。'
  exit 0
fi
source "$workspace/localization_env.sh"
exec ros2 launch g1_velocity_bridge bridge.launch.py "$@"
