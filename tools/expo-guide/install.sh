#!/usr/bin/env bash
set -euo pipefail
here="$(cd -- "$(dirname -- "$0")" && pwd)"
destination="$HOME/g1-expo-guide"
if [[ -e "$HOME/g1-expo" || -L "$HOME/g1-expo" ]]; then
  if [[ "$(readlink -f -- "$HOME/g1-expo")" != "$destination/g1-expo.sh" ]]; then
    printf '%s\n' '已有其他 ~/g1-expo 入口，请保留该文件并检查冲突。' >&2
    exit 1
  fi
fi
python3 "$here/expo-guide.py" check
install -d -m 0755 "$destination"
install -m 0755 -- "$here/g1-expo.sh" "$destination/g1-expo.sh"
install -m 0644 -- "$here/expo-guide.py" "$destination/expo-guide.py"
if [[ ! -L "$HOME/g1-expo" ]]; then
  ln -s -- "$destination/g1-expo.sh" "$HOME/g1-expo"
fi
printf '%s\n' '已安装 ~/g1-expo。可先运行 ~/g1-expo auto --preview-only。'
