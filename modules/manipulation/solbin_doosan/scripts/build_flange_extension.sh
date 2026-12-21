#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
source "$PWD/scripts/env.sh"
vendor_src="${E0509_VENDOR_SRC:-$driver_ws/src/doosan-robot2}"
overlay="$PWD/driver_overlay"
mkdir -p "$overlay/src"
if [[ ! -e "$overlay/src/dsr_controller2" ]]; then
  cp -a "$vendor_src/dsr_controller2" "$overlay/src/"
  ln -s "$vendor_src/dsr_common2" "$overlay/src/dsr_common2"
  cp -a "$PWD/driver_extension/solbin_interfaces" "$overlay/src/"
  python3 "$PWD/driver_extension/apply_extension.py" "$overlay/src/dsr_controller2"
fi
cd "$overlay"
colcon build --packages-select solbin_interfaces dsr_controller2 --allow-overriding dsr_controller2 --cmake-clean-cache --cmake-args -DDRCF_VER=3 -DPython3_EXECUTABLE=/usr/bin/python3
