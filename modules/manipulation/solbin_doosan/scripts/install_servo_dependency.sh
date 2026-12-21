#!/usr/bin/env bash
# Download the ROS Jazzy distribution's Servo package into the project,
# avoiding system changes. Existing MoveIt Jazzy libraries are required.
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
if [[ -x /opt/ros/jazzy/lib/moveit_servo/servo_node ]]; then
  echo "System MoveIt Servo is already installed."
  exit 0
fi
mkdir -p "$PWD/dependencies/moveit_servo"
temp="$(mktemp -d)"
trap 'rm -rf -- "$temp"' EXIT
(
  cd "$temp"
  apt download ros-jazzy-moveit-servo
)
dpkg-deb -x "$temp"/ros-jazzy-moveit-servo_*.deb "$PWD/dependencies/moveit_servo"
