"""One fixed source-pair unit file; no live task, ROS or physics."""
import json,os,sys
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
ROOT=W/'.runtime/simulation_resume_r1017/arrival_diagnostic_candidate_r1427'
assert os.environ.get('INTEGRATED_SANDBOX')=='1'
out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
class Inventory:
    def pytest_sessionfinish(self,session,exitstatus):
        with (out/'test_inventory.json').open('x') as stream:
            json.dump(dict(collected_case_ids=[x.nodeid for x in session.items],exitstatus=int(exitstatus)),stream,sort_keys=True,indent=2)
import pytest
args=['-q','-p','no:cacheprovider','--disable-warnings','--rootdir',str(ROOT),
      '--basetemp',str(out/'pytest_tmp'),'--junitxml',str(out/'junit.xml')]
if sys.argv[1:]==['--collect-only']:args+=['--collect-only']
else:assert not sys.argv[1:]
raise SystemExit(pytest.main(args+[str(ROOT/'tests/test_arrival_missing_proposal_diagnostic.py')],plugins=[Inventory()]))
