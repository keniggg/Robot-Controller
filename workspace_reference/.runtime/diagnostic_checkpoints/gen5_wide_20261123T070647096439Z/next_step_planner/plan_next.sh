#!/usr/bin/env bash
set -euo pipefail
planner_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec /home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/tools/with_local_realsense_sdk.sh /usr/bin/python3 -sB "$planner_root/plan_next.py" "$@"
