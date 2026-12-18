#!/usr/bin/env bash
set -u
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
echo "Workspace: $root"
for cmd in git vcs docker python3; do
  if command -v "$cmd" >/dev/null; then echo "[OK] $cmd"; else echo "[MISSING] $cmd"; fi
done
docker compose version 2>/dev/null || echo '[INFO] Docker Compose unavailable'
if [[ -f /opt/ros/jazzy/setup.bash ]]; then echo '[OK] host ROS Jazzy'; else echo '[INFO] host ROS Jazzy not found (Docker optional)'; fi
df -h "$root"
echo 'No robot/network changes performed.'
