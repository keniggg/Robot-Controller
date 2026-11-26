"""Candidate overlay tests with network, process launch and device access blocked."""
import json
import os
import platform
from pathlib import Path
import sys

ROOT = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
STAGE = Path(__file__).resolve().parent
attempts = []
# Python 3.8 UUID/pytest lazily invokes the read-only uname -p here.
# Cache it before installing the test guard; no ROS or device is involved.
platform.uname()
def guard(event, args):
    blocked = event in ('socket.connect', 'socket.bind', 'subprocess.Popen', 'os.system')
    if event == 'open' and isinstance(args[0], (str, bytes)):
        path = os.fsdecode(args[0])
        blocked |= path.startswith(('/dev/tty', '/dev/serial', '/dev/bus/usb', '/dev/video'))
    if blocked:
        attempts.append(event)
        raise RuntimeError('OFFLINE_GUARD: ' + event)
sys.addaudithook(guard)
for path in (ROOT/'src/alicia_grasp_modes/src', ROOT/'src/alicia_flexible_grasp_supervisor/src',
             ROOT/'src/alicia_grasp_modes/tests', ROOT/'src/alicia_flexible_grasp_supervisor/tests'):
    sys.path.insert(0, str(path))
import alicia_grasp_modes
alicia_grasp_modes.__path__.insert(0, str(STAGE/'candidate_one_view'))
import pytest
code = pytest.main(sys.argv[1:])
modules = {}
for name in ('observe_return_visual', 'observe_return_remote', 'observe_return_task',
             'bilateral_unresolved_observation', 'bilateral_unresolved_plan'):
    module = sys.modules.get('alicia_grasp_modes.'+name)
    if module is not None:
        modules[name] = str(Path(module.__file__).resolve())
        assert Path(module.__file__).resolve().parent == STAGE/'candidate_one_view'
print('OFFLINE_EVIDENCE', json.dumps(dict(blocked_attempts=attempts,
    actual_candidate_imports=modules, pytest_exitcode=code)))
sys.exit(code if not attempts else 99)
