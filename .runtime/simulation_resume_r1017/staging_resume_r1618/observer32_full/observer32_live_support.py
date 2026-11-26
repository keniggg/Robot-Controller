"""Exact one-factor observer transition for the retained one-case task."""
import json
from pathlib import Path
import shutil
import sys

D = Path(__file__).resolve().parent
BASE = D.parents[1]
W = BASE.parents[1]
sys.path[:0] = [str(W), str(BASE)]
from prepare_delivery_trial_support_r1624 import prerequisite_records as historical_prerequisites
from simulation_validation.evidence import checked_path, reference

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
O = C/'observer32_full_plan_r1646'
OLD = C/'source_manifest_r1621.json'
NEW = C/'source_manifest_r1646.json'
FILE = W/'simulation_validation/arrival_input_capture.py'
SOURCE_PLAN = C/'observer32_source_plan_r1635/criteria.json'
COMPONENT = C/'observer32_validation_r1635/results.json'
AUTH = C/'continue_r1642/authorization.json'
PRIOR = C/'runtime_review_r1629/results.json'
PROVENANCE = C/'loader_provenance_component_r1644/results.json'
FACTOR = 'arrival_observer_queue_slots_32_only'
GIB = 2**30


def load(ref):
    return json.loads(checked_path(ref).read_bytes())


def retained_component():
    previous = reference(OLD)
    observed = reference(PRIOR)
    checks = reference(COMPONENT)
    control = reference(AUTH)
    lifecycle = reference(PROVENANCE)
    qualification = load(checks)
    tested = load(reference(SOURCE_PLAN))
    retained = load(observed)
    assert previous['sha256']=='69c45caeadb28d2c6f42e08c098932fd8bb7774c88549d0ac6f1de1eb3eeca12'
    assert observed['sha256']=='931645b6b936fe9c025eb98e100181e5c24d159f6b737d07bfd82d34c702995c'
    assert checks['sha256']=='7373db05d3b052f4c0ce936f2f5b911cbfb51ebbc93e8978fcd9f9d83d8b5def'
    assert lifecycle['sha256']=='e44fc9dd0bb21f073d9d286a47d5b58fb0cfdc98ce8979d1c1659724b062e82e'
    assert control['sha256']=='b1a4f252f6125e011b5fd05153b848cc93a00205a6350909fa73085bd006962c'
    assert retained['cleanup_complete'] is True and retained['source_manifest']==previous
    assert retained['simulation_phase_success'] is False
    assert qualification['all_passed'] is True and qualification['exact_collected_test_coverage'] is True
    assert qualification['collected']==qualification['executed']==83 and qualification['physical_steps']==0
    assert tested['previous_manifest']==previous and tested['source_manifest']==qualification['source_manifest']
    assert tested['changed_sources']==[str(FILE)] and tested['restoration_after_test'] is True
    original=checked_path(tested['original_archive']).read_bytes()
    newer=checked_path(tested['candidate_archive']).read_bytes()
    assert original.replace(b'maxsize=8',b'maxsize=32').replace(b'queue_items=8',b'queue_items=32')==newer
    restored=load(reference(SOURCE_PLAN.parent/'restoration.json'))
    assert restored['canonical_restored']==dict(path=str(FILE),sha256=tested['original_archive']['sha256'])
    assert restored['test_result']==checks and restored['runner_returncode']==0
    assert load(lifecycle)['passed'] is True and load(lifecycle)['executed']==13
    manifest=load(tested['source_manifest'])
    baseline=load(previous)
    observers=manifest['arrival_input_capture_record']
    original_observer=baseline['arrival_input_capture_record']
    restored_metadata=load(observers)
    assert restored_metadata['source_files'][str(FILE)]==tested['candidate_archive']['sha256']
    assert restored_metadata['storage_binding']==load(control)['storage_binding']
    old_record=load(original_observer)
    old_record['source_files'][str(FILE)]=tested['candidate_archive']['sha256']
    assert restored_metadata==old_record
    assert tested['added_sources']==[observers['path']]
    before=baseline['canonical_source_sha256']
    after=manifest['canonical_source_sha256']
    assert set(before)-set(after)==set()
    assert set(after)-set(before)=={observers['path']}
    assert {p for p in before if before[p]!=after[p]}=={str(FILE)}
    assert before[str(FILE)]==tested['original_archive']['sha256']
    assert after[str(FILE)]==tested['candidate_archive']['sha256']
    assert {k:v for k,v in baseline.items() if k not in ('canonical_source_sha256','arrival_input_capture_record')}=={
        k:v for k,v in manifest.items() if k not in ('canonical_source_sha256','arrival_input_capture_record')}
    return tested, checks, lifecycle, control, observed, observers


def verify_live_transition():
    tested, checks, lifecycle, control, observed, observers = retained_component()
    transition = load(reference(O/'source_transition.json'))
    assert transition['previous_manifest']==reference(OLD)
    assert transition['source_manifest']==reference(NEW)
    assert transition['source_manifest']['sha256']==tested['source_manifest']['sha256']
    for key in ('changed_sources','added_sources','original_archive','candidate_archive'):
        assert transition[key]==tested[key]
    assert transition['continuation']==control and transition['closed_prior_task']==observed
    assert transition['observer32_component']==checks and transition['loader_history_checks']==lifecycle
    assert transition['arrival_input_capture_record']==observers
    assert transition['selected_single_factor']==FACTOR and transition['physical_changes']=={}
    assert reference(FILE)['sha256']==transition['candidate_archive']['sha256']
    assert transition['old_results_modified'] is False
    return transition


def prerequisite_records():
    record=historical_prerequisites()
    transition=verify_live_transition()
    budget_ref=reference(O/'absolute_budget.json')
    budget=load(budget_ref)
    assert budget['source_manifest']==transition['source_manifest']
    assert budget['authorization']==transition['continuation']
    assert budget['absolute_task_growth_budget_bytes']==7*GIB and budget['ssd_available_floor_bytes']==11*GIB//2
    assert budget['minimum_available_before_start_bytes']==25*GIB//2
    free=shutil.disk_usage(C).free
    record.update(absolute_budget_plan=budget_ref,
        absolute_budget_evidence=dict(budget, plan=budget_ref, budget_frozen=True,
            current_available_bytes=free,current_start_admission=free>=25*GIB//2),
        arrival_source_plan=reference(O/'source_transition.json'),
        arrival_checks=transition['observer32_component'],arrival_input_capture_record=transition['arrival_input_capture_record'],
        loader_history_checks=transition['loader_history_checks'])
    return record
