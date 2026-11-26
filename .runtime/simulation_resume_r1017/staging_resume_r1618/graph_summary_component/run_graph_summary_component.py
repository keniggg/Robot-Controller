"""Collect or execute the finite final-summary writer component in isolation."""
import argparse
import json
import os
from pathlib import Path

import pytest
from _pytest.junitxml import mangle_test_address
from simulation_validation.evidence import checked_path, reference, write_new
import simulation_validation.evidence as evidence
import simulation_validation.graph_summary_writer as candidate

parser = argparse.ArgumentParser()
parser.add_argument('--collect-only', action='store_true')
args = parser.parse_args()
assert os.environ.get('INTEGRATED_SANDBOX') == '1'
assert os.readlink('/proc/self/ns/net') != os.environ['INTEGRATED_HOST_NET_NS']
out = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
stage = Path(__file__).parent
prep = json.loads((stage/'PREPARATION.json').read_bytes())
source = checked_path(prep['source_manifest'])
base = json.loads(source.read_bytes())
test_manifest = json.loads(Path(os.environ['INTEGRATED_SOURCE_MANIFEST']).read_bytes())
base_map = base['canonical_source_sha256']
test_map = test_manifest['canonical_source_sha256']
expected_additions = {ref['path']: ref['sha256'] for ref in prep['additional_sources']}
assert set(expected_additions).isdisjoint(base_map)
assert test_map == dict(base_map, **expected_additions)
bindings = []
for module, function, ref in (
        (evidence, evidence.write_new, prep['baseline_writer']),
        (candidate, candidate.write_graph_summary, prep['candidate_writer'])):
    path = checked_path(ref)
    assert Path(module.__file__) == path and Path(function.__code__.co_filename) == path
    assert test_map[str(path)] == ref['sha256']
    bindings.append(dict(source=ref, module=module.__name__, co_filename=function.__code__.co_filename))
assert base_map[prep['baseline_writer']['path']] == prep['baseline_writer']['sha256']
write_new(out/'canonical_import_binding.json', dict(schema=1, source_manifest=reference(source),
    pid=os.getpid(), net_namespace=os.readlink('/proc/self/ns/net'), bindings=bindings,
    prospective_candidate_absent_from_base_manifest=True, staging_module_substitution=False,
    physical_steps=0, hardware_connected=False))


class Inventory:
    def pytest_sessionfinish(self, session, exitstatus):
        ids = [item.nodeid for item in session.items]
        junit = []
        for item in ids:
            address = mangle_test_address(item)
            junit.append('.'.join(address[:-1]) + '::' + address[-1])
        write_new(out/'test_inventory.json', dict(collected_case_ids=ids,
            expected_junit_ids=junit, exitstatus=int(exitstatus),
            exact_case_coverage=ids == prep['expected_case_ids'],
            source_manifest=reference(source), physical_steps=0, hardware_connected=False))


command = ['-q', '-p', 'no:cacheprovider', '--disable-warnings', '--rootdir', str(stage),
    '--basetemp', str(out/'pytest_tmp'), '--junitxml', str(out/'junit.xml')]
if args.collect_only:
    command.append('--collect-only')
command.append(str(stage/'test_graph_summary_writer.py'))
raise SystemExit(pytest.main(command, plugins=[Inventory()]))
