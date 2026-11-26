"""Actual isolated selector and affected child checks, never physics acceptance."""
import argparse
import json
import os
from pathlib import Path
import sys

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
parser = argparse.ArgumentParser()
parser.add_argument('--test-file', choices=[
    'test_perception_candidate_selection.py', 'test_arrival_capture_wiring.py', 'test_node_pipe.py'], required=True)
parser.add_argument('--collect-only', action='store_true')
args = parser.parse_args()
assert os.environ.get('INTEGRATED_SANDBOX') == '1'
out = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
sys.path.insert(0, str(W))
import pytest
from _pytest.junitxml import mangle_test_address


class Inventory:
    def pytest_sessionfinish(self, session, exitstatus):
        ids = [item.nodeid for item in session.items]
        with (out / 'test_inventory.json').open('x') as stream:
            json.dump(dict(collected_case_ids=ids,
                expected_junit_ids=['.'.join(mangle_test_address(item)[:-1]) + '::' + mangle_test_address(item)[-1]
                    for item in ids], exitstatus=int(exitstatus),
                source_manifest=os.environ['INTEGRATED_SOURCE_MANIFEST'],
                test_scope='fixed candidate selector and actual child lifecycle; no physical or grasp acceptance',
                hardware_connected=False, physical_steps=0), stream, sort_keys=True, indent=2)


raise SystemExit(pytest.main(['-q', '-p', 'no:cacheprovider', '--disable-warnings',
    '--rootdir', str(W), '--basetemp', str(out / 'pytest_tmp'), '--junitxml', str(out / 'junit.xml'),
    *(['--collect-only'] if args.collect_only else []), str(W / 'simulation_validation' / args.test_file)],
    plugins=[Inventory()]))
