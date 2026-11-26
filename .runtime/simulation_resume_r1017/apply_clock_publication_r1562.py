"""Apply one tested isolated clock adapter, preserving exact prior bytes."""
import argparse
import ast
import copy
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import sys

W = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(W))
from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.isolation import _storage
from simulation_validation.gpu_session_service import unit_info, BROKER, DISPATCH

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
D = W / '.runtime/simulation_resume_r1017/staging_resume_r1539/clock_atomic_r1559'
OLD = C / 'source_manifest_r1521.json'
NEW = C / 'source_manifest_r1562.json'
OUT = C / 'clock_publication_plan_r1562'
TARGET = W / 'simulation_validation/async_transport.py'
CHECKS = C / 'clock_atomic_review_r1572/results.json'

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--checks-sha256', required=True)
args = parser.parse_args()
assert not OUT.exists() and not NEW.exists(), 'new source output exists'
assert reference(OLD)['sha256'] == 'cbe6e048db8ddf56cdc96dd16dc8d524eba4878e81d071aeae9fb7cd49f55348'
assert reference(CHECKS)['sha256'] == args.checks_sha256
checks = json.loads(CHECKS.read_bytes())
assert checks['all_passed'] is True and checks['exact_collected_test_coverage'] is True
assert checks['collected'] == checks['executed'] > 0
assert checks['source_manifest'] == reference(OLD)
assert checks['protected_original_refs_unchanged'] is True
assert json.loads(checked_path(checks['original_failure']).read_bytes())['source_changed'] == []
tested_plan = json.loads(checked_path(checks['criteria']).read_bytes())
assert tested_plan['preparation'] == reference(D/'PREPARATION.json')
assert tested_plan['candidate'] == checks['candidate']
candidate = checked_path(checks['candidate'])
assert candidate == D / 'async_transport_atomic.py'
source = json.loads(OLD.read_bytes())
assert all(reference(p)['sha256'] == h for p, h in source['canonical_source_sha256'].items())
assert source['production_unchanged'] is True
assert reference(TARGET)['sha256'] == 'b70919f789a7b453e3b9cf848cd6088e1d42aba344c1fa463a849c5755e2222f'
before = TARGET.read_bytes(); after = candidate.read_bytes()
old_ast, new_ast = ast.parse(before), ast.parse(after)
old_class = next(n for n in old_ast.body if isinstance(n, ast.ClassDef))
new_class = next(n for n in new_ast.body if isinstance(n, ast.ClassDef))
assert old_class.name == new_class.name == 'AsyncTransport'
old_methods = {n.name: ast.dump(n) for n in old_class.body if isinstance(n, ast.FunctionDef)}
new_methods = {n.name: ast.dump(n) for n in new_class.body if isinstance(n, ast.FunctionDef)}
assert old_methods.keys() == new_methods.keys()
assert {k for k in old_methods if old_methods[k] != new_methods[k]} == {'install', 'bind_module_clocks'}
old_class.body = [n for n in old_class.body if not isinstance(n, ast.FunctionDef)]
new_class.body = [n for n in new_class.body if not isinstance(n, ast.FunctionDef)]
assert ast.dump(old_ast) == ast.dump(new_ast), 'non-method code changed'
control = json.loads((C/'checkpoint/PAUSED.json').read_bytes())
assert control['user_paused'] is False and control.get('new_user_deadline') is None
units = {u: unit_info(u) for u in [BROKER, DISPATCH,
    'simulation-thread-switch-full-r1554.service', 'simulation-render-data-r1553.service',
    'simulation-thread-switch-load-r1556.service']}
assert all(u.get('ActiveState') not in ('active', 'activating', 'deactivating') for u in units.values())
qreview = json.loads((C/'affinity_requalification_r1523/results.json').read_bytes())
q = json.loads(checked_path(qreview['qualification']).read_bytes())
seal = json.loads(checked_path(qreview['accepted_qualification']).read_bytes())
assert qreview['accepted'] and qreview['source_manifest'] == reference(OLD) and q['qualified']
dependencies = dict(q['binding']['sources'])
audits = sorted(checked_path(seal['isolation_result']).parent.glob('imports.*.json'))
assert audits
for path in audits:
    audit = json.loads(path.read_bytes())
    assert audit['complete'] and not audit['violations']
    for item in audit['sources']:
        assert item['sha256'] == item['expected_sha256']
        dependencies[item['path']] = item['sha256']
assert str(TARGET) not in dependencies
assert all(reference(p)['sha256'] == h for p, h in dependencies.items())
storage, binding = _storage(OUT, 'ssd')
assert binding['filesystem_uuid'] == '32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
OUT.mkdir(); (OUT/'before').mkdir(); (OUT/'proposal').mkdir()
(OUT/'before'/TARGET.name).write_bytes(before)
(OUT/'proposal'/TARGET.name).write_bytes(after)
updated = copy.deepcopy(source)
updated['canonical_source_sha256'][str(TARGET)] = reference(candidate)['sha256']
assert set(updated['canonical_source_sha256']) == set(source['canonical_source_sha256'])
write_new(NEW, updated)
write_new(OUT/'criteria.json', dict(schema=1, at_utc=datetime.now(timezone.utc).isoformat(),
    previous_manifest=reference(OLD), source_manifest=reference(NEW), changed_sources=[str(TARGET)],
    added_sources=[], additional_declared_sources={},
    proposed_files=[dict(target=str(TARGET), previous_sha256=reference(TARGET)['sha256'],
        proposal=reference(OUT/'proposal'/TARGET.name))], before=reference(OUT/'before'/TARGET.name),
    candidate_preparation=reference(D/'PREPARATION.json'), targeted_checks=reference(CHECKS),
    first_failure=reference(C/'link_r1552/experiments/thread_switch_full_r1554/physics/production_graph/completion_source_poll/000004.json'),
    previous_failed_review=reference(C/'runtime_review_r1555/results.json'),
    isolated_clock_publication_only=True, physical_model_changed=False, source_time_advanced_by_adapter=False,
    original_deadlines_changed=False, mapping_tolerance_changed=False, production_source_files_modified=False,
    observer32_enabled=False, buffered_reader_enabled=False, thread_switch_ms=.1,
    qualification_reexecuted=False, qualification_execution_manifest=reference(OLD),
    retained_qualification=reference(C/'affinity_requalification_r1523/results.json'),
    retained_qualification_bound_source_count=len(q['binding']['sources']),
    actual_qualification_imports=[reference(p) for p in audits],
    all_qualification_dependencies_current=True, changed_source_not_in_qualification_dependencies=True,
    user_resume=control['resume'], continuation=reference(C/'continue_r1574/authorization.json'),
    storage_binding=binding, old_owned_units=units, maximum_complete_task_entries=1,
    automatic_retry=False, hardware_connected=False, lift_tested=False, helper=reference(__file__)))
storage.validate(OUT, expected=binding)
assert TARGET.read_bytes() == before and candidate.read_bytes() == after
temporary = TARGET.with_name('.async_transport_r1562.tmp')
with temporary.open('xb') as stream:
    stream.write(after); stream.flush(); os.fsync(stream.fileno())
os.replace(temporary, TARGET)
assert all(reference(p)['sha256'] == h for p, h in updated['canonical_source_sha256'].items())
write_new(OUT/'application.json', dict(plan=reference(OUT/'criteria.json'), source_manifest=reference(NEW),
    target=reference(TARGET), before=reference(OUT/'before'/TARGET.name),
    production_unchanged=True, all_frozen_source_hashes_verified=True, services_started=False,
    physical_steps=0, full_task_result_pending=True))
print(json.dumps(dict(source=reference(NEW), plan=reference(OUT/'criteria.json'), applied=reference(TARGET))))
