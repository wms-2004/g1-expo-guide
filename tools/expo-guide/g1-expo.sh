#!/usr/bin/env bash
set -euo pipefail
script="$(readlink -f -- "$0")"
exec python3 "$(dirname -- "$script")/expo-guide.py" "$@"
