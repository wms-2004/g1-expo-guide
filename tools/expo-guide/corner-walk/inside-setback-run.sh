#!/usr/bin/env bash
set -eo pipefail

workspace=/home/unitree/nav_ws
old=/home/unitree/walk_main
bundle=/home/unitree/preflight_bundle
release=/home/unitree/corner_walk_release
run="$1"
exec > >(tee "$run/bootstrap.log") 2>&1

source "$workspace/localization_env.sh"
source "$old/install/local_setup.bash"
source "$old/loop-refined-install/local_setup.bash"
export ROS_HOME="$run/ros"
installed=$(python3 -c 'import g1_nav3d, pathlib; print(pathlib.Path(g1_nav3d.__file__).parent)')
echo "6f58ca0719c2afa69ac3b465177df287716ff504301bcee7b2c965780a9aada7  $installed/path_tracking.py" | sha256sum --quiet -c -
mkdir -p -- "$run/python"
cp -aL -- "$installed" "$run/python/g1_nav3d"
cp -- /home/unitree/corner_path_tracking.py "$run/python/g1_nav3d/path_tracking.py"
export PYTHONPATH="$run/python:$workspace/src/FAST_LIO_LOCALIZATION:${PYTHONPATH:-}"
cp -- "$bundle/"*.yaml "$bundle/"*.npz "$bundle/"*.json "$release/d1-stationary-preview.py" "$run/"
touch "$run/abort.request"
exec python3 -u "$release/setback-run.py" "$run"
