"""Freeze the explicitly selected offline regression; never access ROS/devices."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import time
import types

W = Path(__file__).resolve().parents[2]
B = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
M = B / 'maintenance/r27_observation_planning_20261102'
F = M / 'contact_evidence_wire_fix_20261104_r1'
PREVIOUS = M / 'physical_static_contract_cache_manual_restart_20261104_r1'
sys.path.insert(0, str(W / 'tools'))
from experiment_storage import select


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def ref(path):
    return dict(path=str(path), sha256=sha(path))


def read(reference):
    path = Path(reference['path'])
    assert ref(path) == reference
    return json.loads(path.read_bytes())


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--selection', type=Path, required=True)
    parser.add_argument('--selection-sha256', required=True)
    parser.add_argument('--budget', type=Path, required=True)
    parser.add_argument('--budget-sha256', required=True)
    args = parser.parse_args()
    assert __debug__ and sys.flags.no_user_site
    selection_ref = dict(path=str(args.selection.resolve()), sha256=args.selection_sha256)
    selection = read(selection_ref)
    budget_ref = dict(path=str(args.budget.resolve()), sha256=args.budget_sha256)
    budget = read(budget_ref)
    old_scope_ref = dict(path=str(M / 'planar_physical_start_timing_fix_20261104_r1/target_source_review_r1.json'),
        sha256='fbe9acf836bb734f3504a91d3091167a4d0a4e470ed071f9e16627ad36bbbf54')
    old_scope = read(old_scope_ref)
    storage = select('ssd')
    binding = storage.validate(F, expected=old_scope['storage_binding'])
    assert budget['storage_binding'] == binding
    previous_ref = dict(path=str(PREVIOUS / 'release.json'),
        sha256='32b201c92e620248f86609143a60cf9b68e7ca309a94b5b3c0bb74a224bdc0e3')
    previous = read(previous_ref)
    baseline = read(old_scope['baseline_release'])
    full = read(previous['baseline_full_regression'])
    entry = W / '.runtime/verify_integrated_failure_repair.py'
    assert sha(entry) == baseline['source_sha256'][str(entry.relative_to(W))]
    runner = types.ModuleType('_r29_original_scope')
    runner.__file__ = str(entry)
    exec(compile(entry.read_bytes(), str(entry), 'exec'), runner.__dict__)
    aliases = B / 'maintenance/physical_source_admission_repair_r26_20261030/validation_inputs_r1'
    receipt = read(dict(path=str(aliases / 'alias_receipt.json'),
        sha256='746cefdd6e2f2c78a91aaf76b58c012d188de475d9f35b51385aab3ba85385ae'))
    for row in receipt['aliases']:
        assert sha(Path(row['copy_path'])) == sha(Path(row['alias_path'])) == row['sha256']
    runner.BASE = runner.RUN = aliases
    declared, exclusions = runner.scope()
    extras = old_scope['additional_test_files']
    assert not set(extras).intersection(declared)
    declared = sorted(declared + extras)
    sources = runner.source_manifest(declared)
    for name in old_scope['additional_source_files']:
        sources[name] = sha(W / name)
    selected = selection['test_selection']
    assert selected == sorted(set(selected)) and set(selected) <= set(declared)
    assert set(full['source_sha256']) <= set(sources)
    delta = {p: dict(before_sha256=baseline['source_sha256'].get(p), after_sha256=sources[p])
        for p in sorted(sources) if baseline['source_sha256'].get(p) != sources[p]}
    latest_delta = {p: dict(before_sha256=previous['source_sha256'].get(p), after_sha256=sources[p])
        for p in sorted(sources) if previous['source_sha256'].get(p) != sources[p]}
    full_delta = {p: dict(before_sha256=full['source_sha256'].get(p), after_sha256=sources[p])
        for p in sorted(sources) if full['source_sha256'].get(p) != sources[p]}
    assert all(p in selected for p in full_delta if Path(p).name.startswith('test_')
        and Path(p).suffix == '.py'), 'changed test omitted from real target execution'
    value = dict(schema=1, kind='r27_offline_source_review', reviewed=True,
        created_ns=time.time_ns(), baseline_release=old_scope['baseline_release'],
        previous_production_release=previous_ref, previous_review_declaration_source=old_scope_ref,
        additional_test_files=extras, additional_source_files=old_scope['additional_source_files'],
        source_sha256=sources, declared_source_count=len(sources), declared_test_file_count=len(declared),
        changed_sources=delta, source_delta_from_previous_release=latest_delta,
        test_selection=selected, selection_review=selection_ref, resource_budget=budget_ref,
        worker_count=8, resource_assignment=dict(offline_affinity=list(range(4, 12)),
            realtime_reserved_from_offline=list(range(4)), nice=10, blas_threads=1),
        storage_binding=binding, review_basis='Frozen exact sources; prior full baseline plus directly affected target tests.',
        target_only=True, source_scope_only=True, full_regression_completed=False,
        live_actions_authorized=False, github_sync_authorized=False,
        operator=ref(Path(__file__)))
    output = F / 'target_source_review_r2.json'
    raw = (json.dumps(value, ensure_ascii=False, indent=2, sort_keys=True) + '\n').encode()
    with output.open('xb') as stream:
        stream.write(raw)
        stream.flush()
        os.fsync(stream.fileno())
    assert output.read_bytes() == raw
    storage.validate(output, expected=binding)
    print(json.dumps(dict(review=ref(output), tests=len(selected), sources=len(sources),
        latest_changed_sources=list(latest_delta), full_delta_count=len(full_delta)), ensure_ascii=False))


if __name__ == '__main__':
    main()
