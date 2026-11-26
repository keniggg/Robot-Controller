"""One of four frozen observer32 test files; no service or physics entry."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
D = Path(__file__).resolve().parent
parser = argparse.ArgumentParser()
parser.add_argument('--job', choices=('capture', 'freeze', 'arrival', 'selector'), required=True)
parser.add_argument('--collect-only', action='store_true')
args = parser.parse_args()
assert os.environ.get('INTEGRATED_SANDBOX') == '1'
out = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
inventory = json.loads((D / 'TEST_INVENTORY.json').read_bytes())
job = next(row for row in inventory['jobs'] if row['name'] == args.job)
target = W / 'simulation_validation/arrival_input_capture.py'
expected = '46ccb6a03442b07a6b75f6f98e778624841693b51d89c85a3d4d975857034400'
assert hashlib.sha256(target.read_bytes()).hexdigest() == expected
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
                test_scope='observer32 contracts and selected actual child; no physical acceptance',
                hardware_connected=False, physical_steps=0), stream, sort_keys=True, indent=2)


raise SystemExit(pytest.main(['-q', '-p', 'no:cacheprovider', '--disable-warnings',
    '--rootdir', str(W), '--basetemp', str(out / 'pytest_tmp'), '--junitxml', str(out / 'junit.xml'),
    *(['--collect-only'] if args.collect_only else []), job['test_file']], plugins=[Inventory()]))
