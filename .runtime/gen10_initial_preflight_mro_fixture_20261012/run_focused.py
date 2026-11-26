from pathlib import Path
import argparse
import hashlib
import importlib
import json
import sys
import xml.etree.ElementTree as ET
import pytest

p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--target',required=True);a=p.parse_args()
out=Path(a.output);out.mkdir(parents=True,exist_ok=True)
import test_task_modes as modes
owner=next(c for c in modes.module.ModeAwareGraspTaskNode.__mro__ if c.__name__=='ObserveReturnTask')
import test_observation_compensation_action_lease as reloader
latest=importlib.import_module('alicia_grasp_modes.observe_return_task').ObserveReturnTask
assert owner is not latest and latest is reloader.task.ObserveReturnTask
identity=dict(actual_mro_owner_id=id(owner),namespace_class_id=id(latest),same_class=False,
 actual_method_code_file=owner._observation_measurement_begin.__code__.co_filename,
 namespace_method_code_file=latest._observation_measurement_begin.__code__.co_filename,
 producer_of_reload=str(Path(reloader.__file__).resolve()),
 target=str(Path(a.target).resolve()),target_sha256=hashlib.sha256(Path(a.target).read_bytes()).hexdigest())
args=['-q','-p','no:cacheprovider','--junitxml='+str(out/'pytest.xml'),
      str(Path(modes.__file__).resolve()),str(Path(reloader.__file__).resolve()),a.target,
      '-k','test_motion_lease_handoff_failure_never_retries_or_submits']
code=pytest.main(args)
r=ET.parse(out/'pytest.xml').getroot();suites=list(r) if r.tag=='testsuites' else [r]
counts={k:sum(int(s.attrib.get(k,0)) for s in suites) for k in ('tests','failures','errors','skipped')}
receipt=dict(passed=code==0,returncode=int(code),summary=counts,identity=identity,command=[sys.executable,__file__,*sys.argv[1:]],pytest_args=args,
 no_ros_actions=True,temperature_queried=False)
(out/'result.json').write_text(json.dumps(receipt,indent=2)+'\n')
print(json.dumps(receipt,indent=2))
sys.exit(code)
