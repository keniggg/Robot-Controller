"""Collect/run the frozen constructed endpoint component inside run_isolated."""
import argparse
import json
import os
from pathlib import Path

import pytest
from _pytest.junitxml import mangle_test_address
from simulation_validation.evidence import checked_path, reference, write_new
import simulation_validation.virtual_execution_reference as endpoint

parser = argparse.ArgumentParser()
parser.add_argument('--collect-only', action='store_true')
args = parser.parse_args()
assert os.environ['INTEGRATED_SANDBOX'] == '1'
assert os.readlink('/proc/self/ns/net') != os.environ['INTEGRATED_HOST_NET_NS']
out = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
stage = Path(__file__).parent
prep = json.loads((stage/'PREPARATION.json').read_bytes())
source = json.loads(checked_path(prep['source_manifest']).read_bytes())
test_source = json.loads(Path(os.environ['INTEGRATED_SOURCE_MANIFEST']).read_bytes())
ref = reference(endpoint.__file__)
assert ref in prep['candidate_import_refs']
assert source['canonical_source_sha256'][ref['path']] == ref['sha256']
assert test_source['canonical_source_sha256'][ref['path']] == ref['sha256']
assert endpoint.serialized.__code__.co_filename == ref['path']
write_new(out/'canonical_import_binding.json', dict(schema=1, source_manifest=prep['source_manifest'],
    pid=os.getpid(), net_namespace=os.readlink('/proc/self/ns/net'),
    bindings=[dict(source=ref, module=endpoint.__name__, co_filename=endpoint.serialized.__code__.co_filename)],
    staging_module_substitution=False, physical_steps=0, hardware_connected=False))


class Inventory:
    def pytest_sessionfinish(self, session, exitstatus):
        ids = [item.nodeid for item in session.items]
        junit = []
        for item in ids:
            address = mangle_test_address(item)
            junit.append('.'.join(address[:-1])+'::'+address[-1])
        write_new(out/'test_inventory.json', dict(collected_case_ids=ids,
            expected_junit_ids=junit, exitstatus=int(exitstatus),
            source_manifest=prep['source_manifest'], physical_steps=0, hardware_connected=False))
        if not args.collect_only:
            receipts = [reference(p) for p in sorted((out/'case_receipts').glob('*.json'))]
            rows = [json.loads(checked_path(r).read_bytes()) for r in receipts]
            write_new(out/'case_receipts.json', dict(schema=1, fixture_kind='constructed_fixed_component_input',
                replay_of_1599=False, source_manifest=prep['source_manifest'],
                case_refs=receipts, cases=rows, physical_steps=0, hardware_connected=False))


command = ['-q', '-p', 'no:cacheprovider', '--disable-warnings', '--rootdir', str(stage),
    '--basetemp', str(out/'pytest_tmp'), '--junitxml', str(out/'junit.xml')]
if args.collect_only:
    command.append('--collect-only')
command.append(str(stage/'test_prepare_order.py'))
raise SystemExit(pytest.main(command, plugins=[Inventory()]))
