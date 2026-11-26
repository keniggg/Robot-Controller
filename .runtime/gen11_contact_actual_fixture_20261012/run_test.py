from pathlib import Path
import hashlib
import json
import os
import time
import xml.etree.ElementTree as ET
import pytest

W = Path.cwd()
STAGE = W / '.runtime/gen11_contact_actual_fixture_20261012'
N = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_contact_admission_20261013T011103Z')
OUT = N / 'verification/gen11_contact_fixture_single_file'
OUT.mkdir(exist_ok=False)
sha = lambda p: hashlib.sha256(Path(p).read_bytes()).hexdigest()
scope = ['src/alicia_grasp_modes/tests/test_remote_modes.py']
production = [W / p for p in (
    'src/alicia_grasp_modes/scripts/mode_aware_remote_grasp6d.py',
    'src/alicia_grasp_modes/src/alicia_grasp_modes/station_compute_wait_remote.py',
    'src/alicia_flexible_grasp_supervisor/scripts/remote_grasp6d_node.py')]
files = production + [STAGE / p for p in scope]
before = {str(p): sha(p) for p in files}
start = time.monotonic()
status = pytest.main(['-q', '-p', 'no:cacheprovider', str(STAGE / scope[0]),
                     '--junitxml=' + str(OUT / 'pytest.xml')])
after = {str(p): sha(p) for p in files}
counts = {k: sum(int(s.get(k, 0)) for s in ET.parse(OUT / 'pytest.xml').getroot().iter('testsuite'))
          for k in ('tests', 'errors', 'failures', 'skipped')}
passed = status == 0 and before == after and counts['tests'] > 0 and not any(counts[k] for k in ('errors','failures','skipped'))
result = dict(passed=passed, exit_code=int(status), counts=counts,
    elapsed_sec=time.monotonic()-start, candidate_sources_before=before,
    candidate_sources_after=after, source_unchanged=before==after,
    test_scope=scope, pytest_xml=str(OUT/'pytest.xml'),
    pytest_xml_sha256=sha(OUT/'pytest.xml'),
    ros_master_uri=os.environ.get('ROS_MASTER_URI'), motion_commands_sent=False,
    temperature_queried=False, actual_worktree_test_changed=False)
(OUT/'result.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(dict(passed=passed,counts=counts,output=str(OUT))))
raise SystemExit(0 if passed else 1)
