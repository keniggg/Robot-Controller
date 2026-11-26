import hashlib
import json
import os
from pathlib import Path
import platform
import sys

import pytest

stage = Path(__file__).resolve().parent
root = stage.parents[1] / ".worktrees" / "protocol-v3-upgrade"
supervisor = root / "src/alicia_flexible_grasp_supervisor"
modes = root / "src/alicia_grasp_modes"
for module_path in (supervisor / "src", supervisor / "tests", modes / "src", modes / "tests"):
    sys.path.insert(0, str(module_path))

platform.uname()
blocked = []


def guard(event, args):
    deny = event in ("socket.connect", "socket.bind", "subprocess.Popen", "os.system")
    if event == "open" and isinstance(args[0], (str, bytes)):
        deny |= os.fsdecode(args[0]).startswith(
            ("/dev/tty", "/dev/serial", "/dev/alicia", "/dev/bus/usb", "/dev/video")
        )
    if deny:
        blocked.append(event)
        raise RuntimeError("OFFLINE_ONLY: " + event)


sys.addaudithook(guard)
import alicia_flexible_grasp.robot

candidate = os.environ["CHECK_QUIESCE_CANDIDATE"] == "1"
if candidate:
    alicia_flexible_grasp.robot.__path__.insert(0, str(stage))
from alicia_flexible_grasp.robot import physical_reference_client

loaded = Path(physical_reference_client.__file__).resolve(strict=True)
expected = (stage if candidate else supervisor / "src/alicia_flexible_grasp/robot")
assert loaded == expected / "physical_reference_client.py", loaded
code = pytest.main(sys.argv[1:])
print("OFFLINE_EVIDENCE", json.dumps({
    "blocked_io_attempts": blocked,
    "source_path": str(loaded),
    "source_sha256": hashlib.sha256(loaded.read_bytes()).hexdigest(),
    "pytest_exitcode": int(code),
}))
sys.exit(code if not blocked else 99)
