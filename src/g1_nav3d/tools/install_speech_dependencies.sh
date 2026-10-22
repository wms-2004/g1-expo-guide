#!/usr/bin/env bash
# Ubuntu 22.04 system libraries used through their C ABI; no Python pip packages.
set -euo pipefail
if /usr/bin/python3 - <<'PY'
import ctypes.util
raise SystemExit(0 if all(ctypes.util.find_library(x) for x in
    ('speexdsp', 'webrtc_audio_processing')) else 1)
PY
then
  echo '语音处理依赖已存在。'
  exit 0
fi
if [ "$(id -u)" -eq 0 ]; then
  apt-get install -y libspeexdsp1 libwebrtc-audio-processing1
else
  sudo apt-get install -y libspeexdsp1 libwebrtc-audio-processing1
fi
