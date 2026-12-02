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
cp -- "$bundle/"*.yaml "$bundle/"*.npz "$bundle/"*.json "$release/d1-stationary-preview.py" "$run/"
touch "$run/abort.request"
if [[ -z "${G1_EXPO_DUPLEX_STAGE:-}" ]]; then
    mkdir -p -- "$run/python"
    cp -aL -- "$installed" "$run/python/g1_nav3d"
    cp -- /home/unitree/corner_path_tracking.py "$run/python/g1_nav3d/path_tracking.py"
    export PYTHONPATH="$run/python:$workspace/src/FAST_LIO_LOCALIZATION:${PYTHONPATH:-}"
    exec python3 -u "$release/setback-run.py" "$run"
fi

source "$G1_EXPO_DUPLEX_OVERLAY/local_setup.bash"
installed=$(python3 -c 'import g1_nav3d, pathlib; print(pathlib.Path(g1_nav3d.__file__).parent)')
case "$installed" in "$G1_EXPO_DUPLEX_OVERLAY/"*) ;; *) exit 1 ;; esac
cmp /home/unitree/corner_path_tracking.py "$installed/path_tracking.py"
stage="$G1_EXPO_DUPLEX_STAGE"
lab=$(dirname -- "$stage")
export PYTHONPATH="$lab/python-deps:$workspace/src/FAST_LIO_LOCALIZATION:${PYTHONPATH:-}"
export DUPLEX_ROBOT_URL=ws://127.0.0.1:18848/api/robot/navigation
export DUPLEX_ROBOT_TOKEN="$(<"$lab/body-audio/robot-token")"
export DUPLEX_TOUR_AUDIO_CACHE="$stage/sentence-audio"
export G1_EXPO_NODE="$lab/node-v24.22.3-linux-arm64/bin/node"
grep -qE '^DUPLEX_API_KEY=[^[:space:]]+$' /run/duplex-api.env
tail_ms="$(<"$lab/body-audio/tail-ms")"
[[ "$tail_ms" =~ ^[1-9][0-9]{0,3}$ ]]
test -x "$G1_EXPO_NODE"
test -S "$DUPLEX_RC003_SOCKET"
test -S "$DUPLEX_ALIGN_SOCKET"
native="$lab/body-audio/native"
test -x "$native/lib/g1_velocity_bridge/nav_duplex_pcm_audio"

python3 /home/unitree/prepare-duplex-mission.py "$run/waypoints-preview.yaml" "$run/waypoints-duplex.yaml"
PYTHONPATH="$stage/duplex:$PYTHONPATH" python3 - "$run/waypoints-duplex.yaml" <<'PY'
import os, sys, yaml
from robot_navigation import route_from_snapshot
from sentence_audio import load_route_audio
with open(sys.argv[1], encoding='utf-8') as f:
    mission = yaml.safe_load(f)
route = route_from_snapshot({'waypoints': mission['waypoints'], 'draft_revision': 'preflight'})
load_route_audio(os.environ['DUPLEX_TOUR_AUDIO_CACHE'], route, {})
PY

server= audio=
cleanup_voice() {
    for pid in "$audio" "$server"; do
        if [[ -n "$pid" ]]; then
            kill -TERM "$pid" 2>/dev/null || true
            wait "$pid" || true
        fi
    done
}
trap cleanup_voice EXIT
source "$stage/natural-alignment.sh"
start_natural_server "$stage/full-narration-server.py" --host 127.0.0.1 --port 18848 --g1-body-audio \
    >"$run/duplex-server.log" 2>&1 &
server=$!
AMENT_PREFIX_PATH="$native:${AMENT_PREFIX_PATH:-}" \
    python3 -u -c 'from g1_nav3d.duplex_body_audio import main; main()' --interface eth0 --playback-tail-ms "$tail_ms" \
    >"$run/duplex-media.log" 2>&1 &
audio=$!
python3 -u "$release/setback-run.py" "$run"
