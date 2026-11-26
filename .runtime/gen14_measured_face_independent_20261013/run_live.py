"""Write offline independent verification directly to the approved external disk."""
from pathlib import Path
import hashlib
import json
import os
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
STAGE = W / '.runtime/gen14_arrival_repair_20261013'
N = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_contact_admission_20261013T011103Z')
OUT = N / 'verification' / sys.argv[1]
assert OUT.parent.is_dir() and not OUT.exists()
source_paths = [STAGE / 'src/alicia_grasp_modes/src/alicia_grasp_modes' / name
    for name in ['observation_measured_face.py', 'observation_appearance.py',
                 'arrival_dense_identity.py', 'observation_arrival_confirmation.py']]
source_paths += [STAGE / 'src/alicia_grasp_modes/scripts/unknown_tabletop_perception.py',
                 Path(__file__).with_name('test_measured_face_independent.py'), Path(__file__)]
extra = Path(__file__).with_name('test_measured_face_freeze_lock_independent.py')
source_paths += [extra] + [STAGE / 'src/alicia_grasp_modes/tests' / name for name in
    ['test_measured_face_source_binding.py', 'test_locked_rgb_hold.py',
     'test_observation_measurement_unknown.py', 'test_unknown_stream.py']]
confirmation_test = Path(__file__).with_name('test_measured_face_confirmation_independent.py')
source_paths += [confirmation_test]
train_test = Path(__file__).with_name('test_train_only_proposal_independent.py')
source_paths += [train_test, STAGE / 'src/alicia_grasp_modes/src/alicia_grasp_modes/arrival_train_only_proposal.py']
sha = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
precompute_test = Path(__file__).with_name('test_measured_face_precompute_independent.py')
live_test = Path(__file__).with_name('test_measurement_live_binding_independent.py')
source_paths += [precompute_test, live_test]
before = {str(p): sha(p) for p in source_paths}
prior = N / 'verification/gen14_reporting_integrated_install/result.json'
actual = json.loads(prior.read_text())['source_sha256']
assert all(sha(W / p) == h for p, h in actual.items())
OUT.mkdir()
env = os.environ.copy()
env.update(PYTHONNOUSERSITE='1', PYTHONDONTWRITEBYTECODE='1',
    OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', ROS_MASTER_URI='http://127.0.0.1:1')
env['PYTHONPATH'] = ':'.join([str(STAGE / 'src/alicia_grasp_modes/src'),
    str(STAGE / 'src/alicia_grasp_modes/tests'), env.get('PYTHONPATH', '')])
test_path = Path(__file__).with_name('test_measured_face_independent.py')
selected = [str(extra)] if len(sys.argv) > 2 and sys.argv[2] == 'lock_only' else [str(test_path), str(extra)]
if len(sys.argv) > 2 and sys.argv[2] == 'confirmation_only':
    selected = [str(confirmation_test)]
if len(sys.argv) > 2 and sys.argv[2] == 'train_only':
    selected = [str(train_test)]
if len(sys.argv) > 2 and sys.argv[2] == 'precompute_only':
    selected = [str(precompute_test)]
if len(sys.argv) > 2 and sys.argv[2] == 'live_only':
    selected = [str(live_test)]
command = [sys.executable, '-m', 'pytest', '-q', '-p', 'no:cacheprovider',
           *selected, '--junitxml=' + str(OUT / 'pytest.xml')]
started = time.monotonic()
with (OUT / 'pytest.log').open('w') as log:
    process = subprocess.run(command, cwd=W, env=env, stdout=log, stderr=subprocess.STDOUT)
elapsed = time.monotonic() - started
root = ET.parse(OUT / 'pytest.xml').getroot()
counts = {name: sum(int(suite.attrib.get(name, 0)) for suite in root.findall('testsuite'))
          for name in ['tests', 'failures', 'errors', 'skipped']}
after = {str(p): sha(p) for p in source_paths}
actual_unchanged = all(sha(W / p) == h for p, h in actual.items())
result = dict(passed=process.returncode == 0 and before == after and actual_unchanged,
    summary=counts, returncode=process.returncode, elapsed_sec=elapsed,
    source_sha256=before, source_sha256_after=after, source_unchanged=before == after,
    actual_unchanged=actual_unchanged, actual_source_count=len(actual),
    prior_sha256=sha(prior), pytest_xml_sha256=sha(OUT / 'pytest.xml'),
    command=command, stage=str(STAGE), no_ros_master=True,
    motion_commands_sent=False, temperature_queried=False,
    scope='Synthetic independent photometry, original full-face/source/time/ownership counterexamples; no recorded or physical success claim')
(OUT / 'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
print(json.dumps({k: result[k] for k in ['passed', 'summary', 'source_unchanged', 'actual_unchanged', 'elapsed_sec']}))
