"""Run independent staged GEN13 tests and bind source evidence offline."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

W=Path(__file__).resolve().parents[2]
S=W/'.runtime/gen13_station_fragment_identity_20261012'
ap=argparse.ArgumentParser();ap.add_argument('--output',type=Path,required=True);a=ap.parse_args()
assert os.environ['ROS_MASTER_URI']=='http://127.0.0.1:1'
assert Path('/media/zhuyupei/SanStand').is_mount()
assert Path('/media/zhuyupei/SanStand') in a.output.resolve().parents
a.output.mkdir(exist_ok=False)
os.environ['ROS_LOG_DIR']=str(a.output/'ros')
os.environ['ROS_PACKAGE_PATH']=str(S/'src')+':'+os.environ.get('ROS_PACKAGE_PATH','')
sys.dont_write_bytecode=True
sys.path[:0]=[str(S/p) for p in ('src/alicia_grasp_modes/src','src/alicia_flexible_grasp_supervisor/src',
 'src/alicia_grasp_modes/tests','src/alicia_flexible_grasp_supervisor/tests')]
paths=[S/p for p in ('src/alicia_grasp_modes/scripts/unknown_tabletop_perception.py',
 'src/alicia_grasp_modes/src/alicia_grasp_modes/station_compute_wait_producer.py',
 'src/alicia_grasp_modes/src/alicia_grasp_modes/observation_appearance.py',
 'src/alicia_grasp_modes/src/alicia_grasp_modes/arrival_fragment_group.py')]
tests=[Path(__file__).with_name(name) for name in ('test_gen13_station_identity_independent.py', 'test_gen13_typed_fragment_propagation.py')]
paths.extend(tests)
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
before={str(p):sha(p) for p in paths}
import pytest
started=time.monotonic()
code=pytest.main(['-q','-p','no:cacheprovider','--junitxml='+str(a.output/'pytest.xml'),*[str(p) for p in tests]])
import test_locked_rgb_hold
assert Path(test_locked_rgb_hold.module.__file__).resolve()==paths[0]
after={str(p):sha(p) for p in paths}
counts={key:sum(int(s.attrib.get(key,0)) for s in ET.parse(a.output/'pytest.xml').iter('testsuite'))
 for key in ('tests','errors','failures','skipped')}
result=dict(passed=code==0 and before==after and not any(counts[k] for k in ('errors','failures','skipped')),
 counts=counts,source_sha256=after,sources_before=before,source_unchanged=before==after,
 pytest_xml_sha256=sha(a.output/'pytest.xml'),elapsed_sec=time.monotonic()-started,
 actual_unknown_module_file=test_locked_rgb_hold.module.__file__,motion_commands_sent=False,temperature_queried=False,
 limits=['Original producer/measurement/appearance logic with existing synthetic geometry and inert transport; no physical grasp or real-pixel performance outcome.'])
(a.output/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
print(json.dumps(dict(passed=result['passed'],counts=counts,source_unchanged=before==after)))
raise SystemExit(0 if result['passed'] else 1)
