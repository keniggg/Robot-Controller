"""Five finite constructed receipt checks, distinct from real runtime evidence."""
import copy
import json
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

W = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(W))
from simulation_validation.evidence import reference, write_new, checked_path
from simulation_validation.isolation import _storage, run_isolated
from simulation_validation.batch import resources
C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
D = W / '.runtime/simulation_resume_r1017/staging_resume_r1516/affinity_trial'
O = C / 'cpu_runtime_checks_r1534'
M = C / 'source_manifest_r1521.json'
control = json.loads((C / 'checkpoint/PAUSED.json').read_bytes())
assert not control['user_paused'] and control['resume'] == reference(C / 'resume_r1513/authorization.json')
assert not O.exists()
prep = json.loads((D / 'CPU_EVIDENCE_PREPARATION.json').read_bytes())
for r in prep['helpers']:
    checked_path(r)
resource = resources()
assert {6, 7} <= set(resource['affinity']) and resource['memory']['MemAvailable'] > 6 * 1024**3
storage, binding = _storage(O, 'ssd')
O.mkdir()
test = D / 'test_affinity_runtime_evidence.py'
helper = D / 'affinity_runtime_evidence_r1532.py'
source = json.loads(M.read_bytes())
manifest = copy.deepcopy(source)
for f in (helper, test):
    manifest['canonical_source_sha256'][str(f)] = reference(f)['sha256']
off = O / 'test_source_manifest.json'
write_new(off, manifest)
names = ['test_constructed_startup_receipts_and_direction_override',
    'test_startup_record_and_mask_rejections[missing_receipt-FileNotFoundError]',
    'test_startup_record_and_mask_rejections[foreign_thread_mask-ValueError]',
    'test_startup_record_and_mask_rejections[missing_thread_record-KeyError]',
    'test_startup_record_and_mask_rejections[unbound_policy_reference-ValueError]']
expected = [str(test.relative_to(W)) + '::' + name for name in names]
write_new(O / 'criteria.json', dict(source_manifest=reference(M), test_manifest=reference(off),
    preparation=reference(D / 'CPU_EVIDENCE_PREPARATION.json'), helper=reference(__file__),
    expected_case_ids=expected, cpus=[6, 7], resources=resource, storage_binding=binding,
    evidence='constructed startup receipts only; no physical or actual scheduling acceptance',
    hardware_connected=False, physical_steps=0))
argv = ['-m', 'pytest', '-q', '-p', 'no:cacheprovider', '--disable-warnings', '--rootdir', str(W)]
began = time.monotonic()
col = run_isolated(O / 'collect', off, argv + ['--collect-only', str(test)], cpus=[6, 7], timeout_sec=60.)
ids = [s.strip() for s in (O / 'collect/stdout.log').read_text().splitlines() if s.startswith(str(test.relative_to(W)) + '::')]
assert col['passed'] and ids == expected, ids
run = run_isolated(O / 'run', off, argv + ['--basetemp', str(O / 'run/pytest_tmp'),
    '--junitxml', str(O / 'run/junit.xml'), str(test)], cpus=[6, 7], timeout_sec=60.)
tree = ET.parse(O / 'run/junit.xml')
cases = list(tree.iter('testcase'))
counts = {name: len(list(tree.iter(tag))) for name, tag in [('failures','failure'),('errors','error'),('skipped','skipped')]}
passed = bool(run['passed'] and [c.get('name') for c in cases] == names and not any(counts.values()))
write_new(O / 'results.json', dict(all_passed=passed, collected=len(ids), executed=len(cases),
    exact_collected_case_ids=ids, **counts, source_manifest=reference(M), criteria=reference(O / 'criteria.json'),
    collection=reference(O / 'collect/isolation_result.json'), isolation=reference(O / 'run/isolation_result.json'),
    junit=reference(O / 'run/junit.xml'), wall_sec=time.monotonic()-began,
    helper=reference(helper), physical_steps=0, hardware_connected=False, actual_runtime_cpu_use_claimed=False))
storage.validate(O, expected=binding)
print(json.dumps(dict(all_passed=passed, collected=len(ids), executed=len(cases), **counts)))
if not passed:
    raise SystemExit(2)
