#!/usr/bin/env bash
set -e
workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source /opt/ros/humble/setup.bash
source "$workspace/install/setup.bash"
exec /usr/bin/python3 -u "$workspace/src/g1_nav3d/tools/show_voxels.py" \
  --map "$workspace/maps/scans_terrain3d.yaml" \
  --center 9 -26 0.5 --size 26 26 3.5 "$@"
