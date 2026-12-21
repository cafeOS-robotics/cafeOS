#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
source "$PWD/scripts/env.sh"
if [[ -r "$PWD/driver_overlay/install/local_setup.bash" ]]; then
  source "$PWD/driver_overlay/install/local_setup.bash"
fi
unset CYCLONEDDS_URI
if [[ "${E0509_SIMULATION:-}" == 1 ]]; then export ROS_DOMAIN_ID=49 ROS_LOCALHOST_ONLY=1; fi
WEB_URL="http://127.0.0.1:${E0509_WEB_PORT:-8765}"
mkdir -p logs
export ROS_LOG_DIR="$PWD/logs/ros"
exec 9>logs/start.lock
if curl -fsS "$WEB_URL/api/status" >/dev/null 2>&1; then
  [[ "${1:-}" == "--no-browser" ]] || xdg-open "$WEB_URL"
  exit 0
fi
flock -w 10 9 || { echo "다른 웹 서버 시작 작업 진행 중" >&2; exit 1; }
if curl -fsS "$WEB_URL/api/status" >/dev/null 2>&1; then
  [[ "${1:-}" == "--no-browser" ]] || xdg-open "$WEB_URL"
  exit 0
fi
nohup setsid python3 src/backend.py </dev/null >>logs/backend.log 2>&1 &
pid=$!
echo "$pid" > logs/backend.pid
for _ in {1..48}; do
  if curl -fsS "$WEB_URL/api/status" >/dev/null 2>&1; then
    [[ "${1:-}" == "--no-browser" ]] || xdg-open "$WEB_URL"
    exit 0
  fi
  kill -0 "$pid" 2>/dev/null || { tail -30 logs/backend.log; exit 1; }
  sleep .25
done
kill "$pid" 2>/dev/null || true
echo "웹 시작 타임아웃. logs/backend.log 확인" >&2
exit 1
