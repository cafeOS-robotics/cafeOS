#!/usr/bin/env bash
# Override the driver workspace on other PCs by exporting E0509_WS.
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../../.." && pwd)"
driver_ws="${E0509_WS:-$repo_root/ros2_ws}"
export E0509_VENDOR_SRC="${E0509_VENDOR_SRC:-$repo_root/external/doosan-robot2}"
if [[ -r "$driver_ws/setup-e0509.bash" ]]; then
  source "$driver_ws/setup-e0509.bash"
elif [[ -r "$driver_ws/install/setup.bash" ]]; then
  source /opt/ros/jazzy/setup.bash
  source "$driver_ws/install/setup.bash"
else
  echo "E0509_WS must point to an installed Doosan Jazzy workspace: $driver_ws" >&2
  return 1
fi
unset CYCLONEDDS_URI
