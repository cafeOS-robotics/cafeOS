#!/usr/bin/env bash
set -e
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
[[ -f logs/backend.pid ]] || exit 0
read -r pid < logs/backend.pid
if [[ "$pid" =~ ^[0-9]+$ ]] && [[ -r "/proc/$pid/cmdline" ]] && grep -zq '^src/backend.py$' "/proc/$pid/cmdline" && [[ "$(readlink "/proc/$pid/cwd")" == "$PWD" ]]; then
    kill "$pid"
fi
