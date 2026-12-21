#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"
if [[ $# -eq 0 ]]; then
  printf 'Select your role:\n'
  select role in robot-arm omx serving-robot kiosk integration; do
    [[ -n "$role" ]] && break
  done
else
  role="$1"
fi
case "${role:-}" in
  robot-arm) manifest=arm ;;
  omx) manifest=omx ;;
  serving-robot) manifest=serving ;;
  kiosk) manifest=kiosk ;;
  integration) manifest=integration ;;
  *) echo 'Unknown role' >&2; exit 2 ;;
esac
command -v vcs >/dev/null || { echo 'Install vcstool first (python3-vcstool on ROS-supported Ubuntu).'; exit 1; }
mkdir -p external ros2_ws/src .local
[[ -f .env ]] || cp .env.example .env
vcs import --skip-existing external < repos/common.repos
vcs import --skip-existing external < "repos/$manifest.repos"
printf '%s\n' "$role" > .local/role
echo "Selected $role. Sources only; no dependencies installed or hardware started."
echo "Development shell: docker compose --profile $role run --build --rm $role"
