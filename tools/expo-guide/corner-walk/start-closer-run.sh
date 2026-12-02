#!/usr/bin/env bash
set -euo pipefail

duplex=0
if [[ $# == 4 && $1 == --duplex ]]; then
  duplex=1
  shift
elif [[ $# != 1 ]]; then
  printf 'Usage: bash %s /path/to/checked-field-bundle\n       bash %s --duplex /path/to/checked-field-bundle /path/to/voice-runtime /path/to/integration-install\n' "$0" "$0" >&2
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

if ((duplex)); then
  stage=$(cd -- "$2" && pwd -P)
  overlay=$(cd -- "$3" && pwd -P)
  case "$stage:$overlay" in
    "$workspace/"*:"$workspace/"*) ;;
    *) echo 'Duplex 运行目录和集成安装目录必须位于 PC2 工作区。' >&2; exit 2 ;;
  esac
  : "${G1_RC003_ADDRESS:?请设置已配对遥控器的 G1_RC003_ADDRESS}"
  keyfile="$HOME/.config/g1-duplex/.env"
  test -f "$keyfile" && test ! -L "$keyfile" && test -O "$keyfile"
  test "$(stat -c %a -- "$keyfile")" = 600
  test -s "$overlay/local_setup.bash"
  test -s "$stage/pc2-gpu-alignment.sh"
  test -s "$stage/natural-alignment.sh"
  test -s "$stage/duplex/server.py"
  test -s "$stage/duplex/tools/headless_tour.cjs"
  test -d "$stage/duplex/diagnostics"
  runtime="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
  test -d "$runtime" && test -O "$runtime"
  exec 9>"$runtime/g1-duplex-rc003.lock"
  flock -n 9
  if ss -ltnH | awk '$4 ~ /:18848$/ {used=1} END {exit !used}'; then
    echo 'Duplex 测试端口已占用。' >&2
    exit 1
  fi
fi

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

duplex_args=()
if ((duplex)); then
  umask 077
  mkdir "$run/duplex-diagnostics"
  socket_dir=$(mktemp -d "$runtime/g1-duplex-walk-XXXXXX")
  capture_pid= gpu_alignment=
  cleanup_duplex() {
    for pid in "$gpu_alignment" "$capture_pid"; do
      if [[ -n "$pid" ]]; then
        kill -TERM "$pid" 2>/dev/null || true
        wait "$pid" || true
      fi
    done
    rmdir -- "$socket_dir" 2>/dev/null || true
  }
  trap cleanup_duplex EXIT
  trap 'exit 130' INT
  trap 'exit 143' TERM
  PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$repo/src/g1_nav3d" \
    python3 -u -m g1_nav3d.rc003_capture --socket "$socket_dir/input.sock" --device "$G1_RC003_ADDRESS" \
    >"$run/rc003.log" 2>&1 9>&- &
  capture_pid=$!
  for _ in {1..80}; do
    [[ -S "$socket_dir/input.sock" ]] && break
    kill -0 "$capture_pid" 2>/dev/null || exit 1
    sleep .1
  done
  test -S "$socket_dir/input.sock"
  source "$stage/pc2-gpu-alignment.sh"
  start_gpu_alignment
  duplex_args=(
    --env "G1_EXPO_DUPLEX_STAGE=/home/unitree/nav_ws/${stage#"$workspace/"}"
    --env "G1_EXPO_DUPLEX_OVERLAY=/home/unitree/nav_ws/${overlay#"$workspace/"}"
    --env DUPLEX_RC003_SOCKET=/run/g1-rc003/input.sock --env DUPLEX_ALIGN_SOCKET=/run/g1-rc003/align.sock
    --mount "type=bind,src=$socket_dir,dst=/run/g1-rc003,readonly"
    --mount "type=bind,src=$keyfile,dst=/run/duplex-api.env,readonly"
    --mount "type=bind,src=$run/duplex-diagnostics,dst=/home/unitree/nav_ws/${stage#"$workspace/"}/duplex/diagnostics"
    --mount "type=bind,src=$release/../prepare-duplex-mission.py,dst=/home/unitree/prepare-duplex-mission.py,readonly"
  )
fi

docker=(sudo -n docker run --rm --pull never --init -it --network host --shm-size=256m \
  --security-opt no-new-privileges --cap-drop ALL --user 1000:1000 \
  --name g1-expo-corner-walk --env HOME=/home/unitree --env G1_SENSOR_BACKEND=dds \
  --env ROS_DOMAIN_ID=184 --env ROS_LOCALHOST_ONLY=1 --env PYTHONDONTWRITEBYTECODE=1 \
  --mount "type=bind,src=$workspace,dst=/home/unitree/nav_ws,readonly" \
  --mount "type=bind,src=$run,dst=/home/unitree/nav_ws/diagnostics/$stem" \
  --mount "type=bind,src=$old,dst=/home/unitree/walk_main,readonly" \
  --mount "type=bind,src=$bundle,dst=/home/unitree/preflight_bundle,readonly" \
  --mount "type=bind,src=$release,dst=/home/unitree/corner_walk_release,readonly" \
  --mount "type=bind,src=$tracker,dst=/home/unitree/corner_path_tracking.py,readonly" \
  "${duplex_args[@]}" \
  --workdir "/home/unitree/nav_ws/diagnostics/$stem" --entrypoint /bin/bash \
  "$image" /home/unitree/corner_walk_release/inside-setback-run.sh "/home/unitree/nav_ws/diagnostics/$stem")
if ((duplex)); then
  "${docker[@]}"
else
  exec "${docker[@]}"
fi
