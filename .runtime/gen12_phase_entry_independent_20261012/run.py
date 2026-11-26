"""Offline independent staged imports and evidence, never ROS services."""
from pathlib import Path
import argparse
import hashlib
import importlib.util
import json
import os
import sys
import time
import xml.etree.ElementTree as ET

parser = argparse.ArgumentParser()
parser.add_argument('--output', type=Path, required=True)
parser.add_argument('--tests', nargs='*')
args = parser.parse_args()
W = Path(__file__).resolve().parents[2]
STAGE = W / '.runtime/gen12_phase_entry_frame_owner_20261012'
assert os.environ['ROS_MASTER_URI'] == 'http://127.0.0.1:1'
assert Path('/media/zhuyupei/SanStand').is_mount()
assert Path('/media/zhuyupei/SanStand') in args.output.resolve().parents
args.output.mkdir(exist_ok=False)
os.environ['ROS_LOG_DIR'] = str(args.output / 'observer_ros')
sha = lambda p: hashlib.sha256(Path(p).read_bytes()).hexdigest()
sources = [STAGE / 'src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_task.py',
           STAGE / 'src/alicia_flexible_grasp_supervisor/scripts/grasp_task_node.py',
           Path(__file__).with_name('test_gen12_qualified_phase_independent.py')]
before = {str(p):sha(p) for p in sources}
for path in ['src/alicia_grasp_modes/tests', 'src/alicia_flexible_grasp_supervisor/tests',
             'src/alicia_grasp_modes/src', 'src/alicia_flexible_grasp_supervisor/src']:
    sys.path.insert(0, str(W / path))
import alicia_grasp_modes
alicia_grasp_modes.__path__.insert(0, str(STAGE / 'src/alicia_grasp_modes/src/alicia_grasp_modes'))
spec = importlib.util.spec_from_file_location('_alicia_original_grasp_task', sources[1])
base = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = base
spec.loader.exec_module(base)
import test_task_modes
import alicia_grasp_modes.observe_return_task as task
assert Path(task.__file__).resolve() == sources[0]
assert test_task_modes.base is base
import pytest
started = time.monotonic()
code = pytest.main(['-q', '-p', 'no:cacheprovider', '--junitxml=' + str(args.output / 'pytest.xml'),
                   str(sources[-1]), *(args.tests or [])])
after = {str(p):sha(p) for p in sources}
counts = {key:sum(int(s.attrib.get(key, 0)) for s in ET.parse(args.output / 'pytest.xml').iter('testsuite'))
          for key in ('tests', 'failures', 'errors', 'skipped')}
result = dict(passed=code == 0 and before == after and not any(counts[k] for k in ('failures', 'errors', 'skipped')),
    returncode=int(code), counts=counts, source_sha256=after, sources_before=before,
    source_unchanged=before == after, elapsed_sec=time.monotonic()-started,
    pytest_xml_sha256=sha(args.output / 'pytest.xml'),
    task_mro=[dict(name=c.__name__, module=c.__module__,
        source=getattr(sys.modules.get(c.__module__), '__file__', None)) for c in test_task_modes.module.ModeAwareGraspTaskNode.__mro__],
    motion_commands_sent=False, temperature_queried=False,
    limits=['Only transport, clock and origin capture fixture are inert; original measurement contracts, ACK gates, target association and phase construction execute.',
            'The existing origin fixture mocks bound-plan validation for isolation; this run does not prove contact collision or physical success.'])
(args.output / 'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
print(json.dumps(dict(passed=result['passed'], counts=counts, source_unchanged=before == after)))
raise SystemExit(0 if result['passed'] else 1)
