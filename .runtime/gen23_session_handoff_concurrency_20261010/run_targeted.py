"""Offline-only final concurrent callback regression with frozen source binding."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

WORK = Path.cwd()
OUT = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_restart_20261010T002347Z/gen23_analysis/session_handoff_concurrency')
OUT.mkdir(parents=True, exist_ok=True)
FILES = [
    'src/alicia_grasp_modes/scripts/mode_aware_remote_grasp6d.py',
    'src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_remote.py',
    '.runtime/run_reboot_realigned_grasp_20261010.py',
    'src/alicia_grasp_modes/tests/test_observe_return_session_handoff_concurrency.py',
]
def hashes():
    return {path: hashlib.sha256((WORK/path).read_bytes()).hexdigest() for path in FILES}
before = hashes()
command = [sys.executable, '-m', 'pytest', '-q', '-p', 'no:cacheprovider', FILES[-1],
           '--basetemp', str(OUT/'targeted_r2_tmp'), '--junitxml', str(OUT/'targeted_r2.xml')]
with (OUT/'targeted_r2.log').open('w') as log:
    result = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT)
after = hashes()
tree = ET.parse(str(OUT/'targeted_r2.xml')).getroot()
cases = list(tree.iter('testcase'))
counts = dict(total=len(cases), passed=sum(not any(c.tag in ('failure', 'error', 'skipped') for c in row) for row in cases),
              failed=sum(row.find('failure') is not None for row in cases),
              errors=sum(row.find('error') is not None for row in cases))
report = dict(command=command, exit_code=result.returncode, counts=counts,
    source_sha256=before, source_before_sha256=before, source_after_sha256=after,
    source_unchanged=before == after, hardware_access=False,
    limitations=[
        'Real mode worker/replan/session callback wrappers and locks; expensive inner planner is a cooperative simulation.',
        'No ROS transport, controller, or physical task is tested.',
        'Runner source is frozen provenance only; tests do not validate its one-line authorization literal change.',
    ])
(OUT/'targeted_r2_manifest.json').write_text(json.dumps(report, indent=2)+'\n')
print(json.dumps(dict(exit_code=result.returncode, counts=counts, source_unchanged=before == after)))
sys.exit(result.returncode or (0 if before == after else 2))
