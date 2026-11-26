"""Explicit frozen observer import; constructed-call tests, no ROS or physics."""
import importlib.util
import json
import os
from pathlib import Path
import sys

W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
ROOT=W/'.runtime/simulation_resume_r1017/arrival_capture_component_r1458'
assert os.environ.get('INTEGRATED_SANDBOX')=='1'
out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
import simulation_validation
name='simulation_validation.arrival_input_capture'
assert name not in sys.modules
spec=importlib.util.spec_from_file_location(name,ROOT/'arrival_input_capture.py')
subject=importlib.util.module_from_spec(spec);sys.modules[name]=subject
spec.loader.exec_module(subject);setattr(simulation_validation,'arrival_input_capture',subject)
import pytest
from _pytest.junitxml import mangle_test_address

class Inventory:
    def pytest_sessionfinish(self,session,exitstatus):
        ids=[x.nodeid for x in session.items]
        with (out/'test_inventory.json').open('x') as stream:
            json.dump(dict(collected_case_ids=ids,
                expected_junit_ids=['.'.join(mangle_test_address(x)[:-1])+'::'+mangle_test_address(x)[-1] for x in ids],
                exitstatus=int(exitstatus),source_manifest=os.environ['INTEGRATED_SOURCE_MANIFEST'],
                actual_capture_module_path=subject.__file__,test_scope='constructed-call observer contracts only',
                hardware_connected=False,physics_steps=0),stream,sort_keys=True,indent=2)

args=['-q','-p','no:cacheprovider','--disable-warnings','--rootdir',str(ROOT),
    '--basetemp',str(out/'pytest_tmp'),'--junitxml',str(out/'junit.xml')]
if sys.argv[1:]==['--collect-only']:args+=['--collect-only']
else:assert not sys.argv[1:]
raise SystemExit(pytest.main(args+[str(ROOT/'tests/test_arrival_input_capture.py')],plugins=[Inventory()]))
