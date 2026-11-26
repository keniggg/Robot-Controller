"""Run the original 12 diagnostic checks against actual canonical source1592."""
import argparse
import json
import os
from pathlib import Path

import pytest
from _pytest.junitxml import mangle_test_address
from simulation_validation.evidence import checked_path, reference, write_new

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
parser = argparse.ArgumentParser()
parser.add_argument('--collect-only', action='store_true')
args = parser.parse_args()
assert os.environ.get('INTEGRATED_SANDBOX') == '1'
assert os.readlink('/proc/self/ns/net') != os.environ['INTEGRATED_HOST_NET_NS']
out = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
stage = Path(__file__).parent
source = C/'source_manifest_r1592.json'
manifest = json.loads(source.read_bytes())
test_manifest = json.loads(Path(os.environ['INTEGRATED_SOURCE_MANIFEST']).read_bytes())

# Normal imports must load the newly applied real package paths. Do not inject
# a staging module into sys.modules as the independent component did.
import simulation_validation.planning_diagnostics as diagnostic
import simulation_validation.support_diagnostic_codec as codec

bindings = []
for module, function, filename in (
        (diagnostic, diagnostic.PlanningDiagnostics.capture_observation_support, 'planning_diagnostics.py'),
        (codec, codec.Codec.encode, 'support_diagnostic_codec.py')):
    target = W/'simulation_validation'/filename
    assert Path(module.__file__) == target and Path(function.__code__.co_filename) == target
    actual = reference(target)
    assert actual['sha256'] == manifest['canonical_source_sha256'][str(target)]
    assert actual['sha256'] == test_manifest['canonical_source_sha256'][str(target)]
    bindings.append(dict(source=actual, module=module.__name__, co_filename=function.__code__.co_filename))
write_new(out/'canonical_import_binding.json', dict(schema=1, source_manifest=reference(source),
    pid=os.getpid(), net_namespace=os.readlink('/proc/self/ns/net'), bindings=bindings,
    staging_module_substitution=False, physical_steps=0, hardware_connected=False))


class Inventory:
    def pytest_sessionfinish(self, session, exitstatus):
        ids = [item.nodeid for item in session.items]
        expected = []
        for item in ids:
            address = mangle_test_address(item)
            expected.append('.'.join(address[:-1]) + '::' + address[-1])
        write_new(out/'test_inventory.json', dict(collected_case_ids=ids,
            expected_junit_ids=expected, exitstatus=int(exitstatus),
            source_manifest=reference(source), physical_steps=0, hardware_connected=False))


command = ['-q', '-p', 'no:cacheprovider', '--disable-warnings', '--rootdir', str(stage),
    '--basetemp', str(out/'pytest_tmp'), '--junitxml', str(out/'junit.xml')]
if args.collect_only:
    command.append('--collect-only')
command.append(str(stage/'test_planning_diagnostics.py'))
raise SystemExit(pytest.main(command, plugins=[Inventory()]))
