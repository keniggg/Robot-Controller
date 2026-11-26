"""Collect/run the fixed two-file affinity contract set in one eight-CPU isolate."""
import argparse
import json
import os
from pathlib import Path
import sys

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(W))
parser = argparse.ArgumentParser()
parser.add_argument('--collect-only', action='store_true')
args = parser.parse_args()
assert os.environ.get('INTEGRATED_SANDBOX') == '1'
assert json.loads(os.environ['SIMULATION_EXPERIMENT_CPU_BUDGET']) == list(range(4, 12))
assert os.environ['INTEGRATED_HOST_NET_NS'] != os.readlink('/proc/self/ns/net')
out = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
manifest = Path(os.environ['INTEGRATED_SOURCE_MANIFEST'])
source = json.loads(manifest.read_bytes())
assert 'process_affinity_record' not in source, 'contract fixtures require the declared default-off manifest'
from simulation_validation.evidence import reference
from simulation_validation import process_affinity
actual = reference(process_affinity.__file__)
assert actual['path'] == str(W / 'simulation_validation/process_affinity.py')
assert actual['sha256'] == '4f41bd63c686f690d4e41457aa449a3d2b1a21d7ab10c21e09f15ba6f1b8b597'
assert source['canonical_source_sha256'][actual['path']] == actual['sha256']
files = [W / 'simulation_validation/test_process_affinity_policy.py',
         W / 'simulation_validation/test_process_affinity.py']
assert reference(files[0])['sha256'] == '8ee9665bfd9a834a7ee46725fe329af151c7c28e6dab321b75ed1d76965a8fc4'
for path in files:
    assert source['canonical_source_sha256'][str(path)] == reference(path)['sha256']
import pytest
from _pytest.junitxml import mangle_test_address


class Inventory:
    def pytest_sessionfinish(self, session, exitstatus):
        ids = [item.nodeid for item in session.items]
        with (out / 'test_inventory.json').open('x') as stream:
            json.dump(dict(collected_case_ids=ids,
                expected_junit_ids=['.'.join(mangle_test_address(item)[:-1]) + '::' + mangle_test_address(item)[-1]
                    for item in ids], exitstatus=int(exitstatus),
                source_manifest=reference(manifest), affinity_module=actual,
                test_files=[reference(path) for path in files],
                intact_cpu_budget=list(range(4, 12)),
                actual_namespace_is_private=True,
                test_scope='bounded role affinity and actual thread/exec inheritance; no physical performance acceptance',
                hardware_connected=False, physical_steps=0), stream, sort_keys=True, indent=2)


raise SystemExit(pytest.main(['-q', '-p', 'no:cacheprovider', '--disable-warnings',
    '--rootdir', str(W), '--basetemp', str(out / 'pytest_tmp'), '--junitxml', str(out / 'junit.xml'),
    *(['--collect-only'] if args.collect_only else []), *map(str, files)], plugins=[Inventory()]))
