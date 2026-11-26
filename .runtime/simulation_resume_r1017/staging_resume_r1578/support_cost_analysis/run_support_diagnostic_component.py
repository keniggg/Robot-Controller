"""Reuse isolated pytest collection/execution; does not start a graph or world."""
import argparse
import json
import os
from pathlib import Path

import pytest
from _pytest.junitxml import mangle_test_address
from simulation_validation.evidence import write_new

parser = argparse.ArgumentParser()
parser.add_argument('--collect-only', action='store_true')
args = parser.parse_args()
assert os.environ.get('INTEGRATED_SANDBOX') == '1'
out = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
stage = Path(__file__).parent


class Inventory:
    def pytest_sessionfinish(self, session, exitstatus):
        ids = [item.nodeid for item in session.items]
        expected = []
        for item in ids:
            address = mangle_test_address(item)
            expected.append('.'.join(address[:-1]) + '::' + address[-1])
        write_new(out/'test_inventory.json', dict(collected_case_ids=ids,
            expected_junit_ids=expected, exitstatus=int(exitstatus),
            source_manifest=os.environ.get('INTEGRATED_SOURCE_MANIFEST'),
            scope='diagnostic encoder component; stored support verdicts not recomputed',
            physical_steps=0, hardware_connected=False))


command = ['-q', '-p', 'no:cacheprovider', '--disable-warnings', '--rootdir', str(stage),
           '--basetemp', str(out/'pytest_tmp'), '--junitxml', str(out/'junit.xml')]
if args.collect_only:
    command.append('--collect-only')
command.append(str(stage/'test_support_diagnostic_codec.py'))
raise SystemExit(pytest.main(command, plugins=[Inventory()]))
