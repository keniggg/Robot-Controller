"""Collect and execute one frozen PREPARE regression inventory in isolation."""
import argparse
import json
import os
from pathlib import Path

import pytest

from simulation_validation.evidence import checked_path, write_new


parser = argparse.ArgumentParser()
parser.add_argument('--criteria', type=Path, required=True)
parser.add_argument('--collect-only', action='store_true')
args = parser.parse_args()
root = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
assert os.environ['INTEGRATED_SANDBOX'] == '1'
assert os.readlink('/proc/self/ns/net') != os.environ['INTEGRATED_HOST_NET_NS']
criteria = json.loads(args.criteria.read_bytes())


class Inventory:
    def pytest_collection_finish(self, session):
        names = [Path(item.nodeid.split('::', 1)[0]).name + '::' + item.nodeid.split('::', 1)[1]
                 for item in session.items]
        if len(names) != len(set(names)) or any(not name for name in names):
            raise ValueError('regression inventory duplicated')
        guard = [name for name in names if name.startswith(criteria['guard_name'] + '::')]
        if guard != criteria['expected_guard_ids']:
            raise ValueError('unexpected PREPARE cases: ' + repr(guard))
        write_new(root/'inventory.json', dict(ids=names, guard_ids=guard))


command = ['-q', '-p', 'no:cacheprovider', '--disable-warnings', '--basetemp', str(root/'pytest_tmp'),
           '--junitxml', str(root/'junit.xml')]
if args.collect_only:
    command.append('--collect-only')
command.extend(str(checked_path(ref)) for ref in criteria['test_files'])
raise SystemExit(pytest.main(command, plugins=[Inventory()]))
