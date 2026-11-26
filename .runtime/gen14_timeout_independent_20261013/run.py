"""Offline exact-source baseline/candidate comparison for reporting only."""
import argparse
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

W=Path(__file__).resolve().parents[2]
STAGE=W/'.runtime/gen14_measurement_timeout_reason_20261013'
ap=argparse.ArgumentParser();ap.add_argument('--target',choices=['baseline','candidate'],required=True)
ap.add_argument('--output',type=Path,required=True);a=ap.parse_args()
assert os.environ['ROS_MASTER_URI']=='http://127.0.0.1:1'
assert Path('/media/zhuyupei/SanStand').is_mount()
a.output.mkdir(exist_ok=False);os.environ['ROS_LOG_DIR']=str(a.output/'ros')
sys.dont_write_bytecode=True
sys.path[:0]=[str(STAGE/'src/alicia_grasp_modes/tests'),str(Path(__file__).parent),
 str(W/'src/alicia_grasp_modes/tests'),str(W/'src/alicia_grasp_modes/src'),
 str(W/'src/alicia_flexible_grasp_supervisor/src')]
relative='src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_task.py'
source=(W if a.target=='baseline' else STAGE)/relative
def load(name,path):
    spec=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(spec)
    sys.modules[name]=m;spec.loader.exec_module(m);return m
import alicia_grasp_modes
target=load('alicia_grasp_modes.observe_return_task',source)
alicia_grasp_modes.observe_return_task=target
author_path=STAGE/'src/alicia_grasp_modes/tests/test_measurement_timeout_reason.py'
author=load('test_measurement_timeout_reason',author_path);author.task=target
tests=[author_path,Path(__file__).with_name('test_measurement_timeout_independent.py'),
       W/'src/alicia_grasp_modes/tests/test_observe_return_measurement.py']
paths=[source,*tests,W/'src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_measurement.py']
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
before={str(p):sha(p) for p in paths}
import pytest
rc=pytest.main(['-q','-p','no:cacheprovider','--junitxml='+str(a.output/'pytest.xml'),*map(str,tests)])
after={str(p):sha(p) for p in paths}
counts={k:sum(int(s.attrib.get(k,0)) for s in ET.parse(a.output/'pytest.xml').iter('testsuite'))
 for k in ('tests','failures','errors','skipped')}
failed=[t.attrib.get('name') for t in ET.parse(a.output/'pytest.xml').iter('testcase') if t.find('failure') is not None]
assert Path(author.task.__file__).resolve()==source
import test_observe_return_measurement as existing
assert existing.task is target
result=dict(passed=rc==0,target=a.target,source_unchanged=before==after,counts=counts,
 failed_tests=failed,source_sha256=after,pytest_xml_sha256=sha(a.output/'pytest.xml'),
 actual_loaded_source=str(source),no_ros_master=True,motion_commands_sent=False,temperature_queried=False,
 limits=['Original publish/ACK/live-validation methods with inert transport and controlled clocks; no physical motion.'])
(a.output/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
print(json.dumps({k:result[k] for k in ('passed','target','source_unchanged','counts','failed_tests')}))
raise SystemExit(rc)
