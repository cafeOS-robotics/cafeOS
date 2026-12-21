#!/usr/bin/env bash
# Explicit operator action; never called at web startup or on reconnect.
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
source "$PWD/scripts/env.sh"
python3 - <<'PY'
from pathlib import Path
import json
cfg=json.loads(Path('config/settings.json').read_text())
if not cfg.get('tool_verified'):
    raise SystemExit('실측 TCP/충돌 모델 확인 후 활성화하십시오.')
PY
read -r -p "로봇 작업 반경 및 물리적 비상정지 확인 후 ENABLE 입력: " confirmation
[[ "$confirmation" == ENABLE ]] || exit 1
exec ros2 run controller_manager spawner dsr_moveit_controller -c /dsr01/controller_manager --controller-manager-timeout 15
