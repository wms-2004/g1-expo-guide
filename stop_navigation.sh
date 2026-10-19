#!/usr/bin/env bash
set -e
workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source "$workspace/localization_env.sh"
timeout 8 ros2 service call /nav/enable_motion std_srvs/srv/SetBool '{data: false}'
