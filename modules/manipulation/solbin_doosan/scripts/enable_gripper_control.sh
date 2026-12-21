#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
source "$PWD/scripts/env.sh"
python3 - <<'PY'
import json
from pathlib import Path
g=json.loads(Path('config/settings.json').read_text())['gripper']
keys=('open_position','close_position','goal_current_raw','profile_velocity','profile_acceleration')
if not g['control_verified'] or any(not isinstance(g[k],int) for k in keys):
    raise SystemExit('그리퍼 위치, 힘, 속도, 가속도를 검증한 후 활성화하십시오.')
PY
read -r -p "그리퍼 주변 안전과 실제 장치/파지 조건 확인 후 ENABLE GRIPPER 입력: " approval
[[ "$approval" == "ENABLE GRIPPER" ]] || exit 1
exec ros2 param set /dsr01/dsr_controller2 solbin_allow_gripper_writes true
