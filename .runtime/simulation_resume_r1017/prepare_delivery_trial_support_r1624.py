"""Bind one PREPARE trial to its tested source and verified historical inputs."""
import json
from pathlib import Path
import shutil
import sys

W = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(W))
from simulation_validation.evidence import checked_path, reference

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
SOURCE = C/'source_manifest_r1621.json'
PLAN = C/'prepare_delivery_plan_r1621/criteria.json'
CHECKS = C/'prepare_delivery_checks_r1622c/results.json'
CAPACITY_PLAN = C/'prepare_delivery_budget_r1624/criteria.json'
PRIOR_MASTER = C/'support_diagnostic_full_plan_r1595/criteria.json'
GIB = 1024**3
GROWTH = 7*GIB
FLOOR = 11*GIB//2
ADMISSION = 25*GIB//2


def read(ref):
    return json.loads(checked_path(ref).read_bytes())


def prepare_delivery_source_transition():
    plan = read(reference(PLAN))
    assert plan['source'] == reference(SOURCE)
    old = read(plan['previous_source'])['canonical_source_sha256']
    new = read(plan['source'])['canonical_source_sha256']
    changed = {path for path in old.keys() & new.keys() if old[path] != new[path]}
    added = new.keys()-old.keys()
    assert not old.keys()-new.keys()
    assert changed == set(plan['before']) == {row['path'] for row in plan['changed']}
    assert added == {row['path'] for row in plan['added']}
    for path, archive in plan['before'].items():
        checked_path(archive)
        assert old[path] == archive['sha256']
    for row in plan['changed'] + plan['added']:
        assert new[row['path']] == row['sha256']
        checked_path(row)
    return dict(previous_source=plan['previous_source'], source=plan['source'],
                archive=plan['before'], changed=plan['changed'], added=plan['added'],
                original_production_unchanged=True)


def prerequisite_records():
    prior = reference(PRIOR_MASTER)
    assert prior['sha256'] == '6fca6c852be9f3895d92ab4faabc95dfda38b586b90e3d27a44162b70a8f2097'
    records = read(prior)['prerequisites']
    # Verify historical top-level artifact bytes. Their results are attributed
    # to the actual historical runs and are never counted as new regressions.
    for ref in records.values():
        if isinstance(ref, dict) and set(ref) == {'path', 'sha256'}:
            checked_path(ref)
    plan_ref, checks_ref, budget_ref = map(reference, (PLAN, CHECKS, CAPACITY_PLAN))
    checks = read(checks_ref)
    assert checks['all_passed'] and checks['source_manifest'] == reference(SOURCE)
    assert checks['physical_steps'] == 0 and not checks['hardware_connected']
    budget = read(budget_ref)
    assert budget['source_manifest'] == reference(SOURCE)
    assert budget['prepare_delivery_checks'] == checks_ref
    assert budget['absolute_task_growth_budget_bytes'] == GROWTH
    assert budget['ssd_available_floor_bytes'] == FLOOR
    assert budget['minimum_available_before_start_bytes'] == ADMISSION
    assert budget['monitor_period_sec'] == 2 and budget['resource_stop_may_abort_task']
    free = shutil.disk_usage(C).free
    records.update(absolute_budget_plan=budget_ref,
        absolute_budget_evidence=dict(budget, plan=budget_ref, budget_frozen=True,
            current_available_bytes=free, current_start_admission=free >= ADMISSION),
        prepare_delivery_plan=plan_ref, prepare_delivery_checks=checks_ref,
        prepare_delivery_source_transition=prepare_delivery_source_transition(),
        actual_prior_prerequisites=prior)
    return records
