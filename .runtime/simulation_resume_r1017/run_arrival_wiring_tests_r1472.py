"""Actual isolated selector/child lifecycle checks, not physics acceptance."""
import argparse,json,os,sys
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
p=argparse.ArgumentParser();p.add_argument('--test-file',choices=['test_arrival_capture_wiring.py','test_node_pipe.py'],required=True)
p.add_argument('--collect-only',action='store_true');a=p.parse_args()
assert os.environ.get('INTEGRATED_SANDBOX')=='1'
out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT']);sys.path.insert(0,str(W))
import pytest
from _pytest.junitxml import mangle_test_address
class Inventory:
    def pytest_sessionfinish(self,session,exitstatus):
        ids=[item.nodeid for item in session.items]
        with (out/'test_inventory.json').open('x') as f:
            json.dump(dict(collected_case_ids=ids,
                expected_junit_ids=['.'.join(mangle_test_address(item)[:-1])+'::'+mangle_test_address(item)[-1] for item in ids],
                exitstatus=int(exitstatus),source_manifest=os.environ['INTEGRATED_SOURCE_MANIFEST'],
                test_scope='isolated selector and actual child lifecycle; no physics or grasp'),f,sort_keys=True,indent=2)
raise SystemExit(pytest.main(['-q','-p','no:cacheprovider','--disable-warnings',
    '--rootdir',str(W),'--basetemp',str(out/'pytest_tmp'),'--junitxml',str(out/'junit.xml'),
    *(['--collect-only'] if a.collect_only else []),str(W/'simulation_validation'/a.test_file)],plugins=[Inventory()]))
