"""One explicit source-bound pytest file; no candidate import plugin."""
import argparse
import json
import os
from pathlib import Path
import sys

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
NAMES = (
    'test_production_candidate_loader.py', 'test_a_twin_evaluator.py',
    'test_graph_process.py', 'test_twin_boundary.py', 'test_closure_phase.py',
    'test_qualification_scan_cache.py', 'test_simulation_parameter_record.py',
    'test_graph_ipc_wall_budget.py', 'test_direct_graph_pipe.py')

class Inventory:
    def pytest_sessionfinish(self, session, exitstatus):
        out = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
        value = dict(collected_case_ids=[x.nodeid for x in session.items],
            collected=len(session.items),exitstatus=int(exitstatus),
            source_manifest=os.environ['INTEGRATED_SOURCE_MANIFEST'],
            hardware_connected=False,physical_steps_started_by_runner=0)
        with (out/'test_inventory.json').open('x') as stream:
            json.dump(value,stream,sort_keys=True,indent=2)

if __name__=='__main__':
    p = argparse.ArgumentParser()
    p.add_argument('--test-file',choices=NAMES,required=True)
    p.add_argument('--collect-only',action='store_true')
    a = p.parse_args()
    assert os.environ.get('INTEGRATED_SANDBOX') == '1'
    out = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    sys.path.insert(0,str(W))
    import pytest
    raise SystemExit(pytest.main(['-q','-p','no:cacheprovider','--disable-warnings',
        '--rootdir',str(W),'--basetemp',str(out/'pytest_tmp'),'--junitxml',str(out/'junit.xml'),
        *(['--collect-only'] if a.collect_only else []),
        str(W/'simulation_validation'/a.test_file)],plugins=[Inventory()]))
