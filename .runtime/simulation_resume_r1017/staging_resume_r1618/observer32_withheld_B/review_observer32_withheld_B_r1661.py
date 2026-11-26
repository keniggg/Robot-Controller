"""Review one predeclared complete R5 supplemental-view through loaded-closure case.

No physics is advanced and no missing original result is manufactured. Failed
and incomplete runs still receive a review. Only the exact owned data services
are closed, in finally, after the task itself is verified stopped.
"""
import argparse
import ast
import difflib
import collections
import datetime
import hashlib
import importlib.util
import inspect
import io
import json
import math
from pathlib import Path
import subprocess
import sys
import struct
import textwrap
from types import FunctionType

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(W))
from simulation_validation.evidence import checked_path, digest, reference, write_new
from simulation_validation.gpu_session_service import BROKER, DISPATCH, unit_info
from simulation_validation.isolation import _storage

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
P = G = TASK = None
MASTER_PATH = C/'observer32_withheld_B_plan_r1658/criteria.json'
HISTORICAL_OBSERVER_PLAN = C/'observer32_full_plan_r1646'
A_CONTROL_REVIEW = C/'runtime_review_r1656/results.json'
A_CONTROL_REVIEW_SHA = '061c75f541d03820d168068c8d8b30ebb57c42ad2f5e30a5d34783b3cc045922'
B_INITIAL = C/'initial_pose_preflight_r1302/B/results.json'
B_PREFLIGHT = C/'initial_pose_preflight_r1302/B/geometric_acceptance.json'
B_WORLD = C/'rectangular_box_r873/box/world.json'
B_INPUT_SHA = '4ddd1d070ae6cf682940f583fe2f752db19919b2b1bd2f99eb4fd145b722a7ed'
B_PREFLIGHT_SHA = 'c8666988d92dbf7e1601570b3eaad2129bbbe980e1e9c12ab8497183503e7159'
B_WORLD_SHA = 'dd526dbdd5e20a1da3c3ea6db3bae0eac3ffbf81bc48d8dd2e16c03bbee3f1d0'
MASTER_REF = CASE = LAUNCH_ROOT = RUNTIME_PLAN = REVIEW_OUTPUT = PREVIOUS_REVIEW_REF = None
DISPLAY = 'simulation-resident-display-r1017.service'
MANIFEST = C/'source_manifest_r1646.json'
OBSERVER_BASELINE_MANIFEST = C/'source_manifest_r1621.json'
ACTIVE_CONTINUATION = C/'continue_r1642/authorization.json'
OBSERVER_WRITER = W/'simulation_validation/arrival_input_capture.py'
REVIEWER = Path(__file__).resolve()
B_FACTOR = 'withheld_B_initial_pose_only'
RETAINED_COMMON_SOURCE = C/'source_manifest_r1403.json'
QUALIFICATION_SOURCE = C/'source_manifest_r1521.json'
CODEC_PLAN = C/'sensor_codec_plan_r1443/criteria.json'
ARRIVAL_PLAN = C/'arrival_capture_plan_r1470/criteria.json'
CALLER_PLAN = C/'perception_candidate_plan_r1500/criteria.json'
CONTROL_SOURCE = C/'source_manifest_r1562.json'
RESUME_SOURCE = C/'source_manifest_r1471.json'
AFFINITY_PLAN = C/'affinity_plan_r1520/criteria.json'
CLOCK_PLAN = C/'clock_publication_plan_r1562/criteria.json'
DIAG_PLAN = C/'support_diagnostic_plan_r1592/criteria.json'
FAILED_STORAGE_PLAN = C/'sensor_storage_plan_r1423/criteria.json'
CODEC_SUPPORT = REVIEWER.parent.parent/'observer32_full/observer32_live_support.py'
sys.path.insert(0,str(W/'.runtime/simulation_resume_r1017'))
from support_diagnostic_trial_support_r1595 import actual_support_diagnostic_evidence, diagnostic_source_transition, actual_clock_publication_binding, clock_source_transition, failed_storage_transition, codec_source_transition, historical_arrival_transition, caller_source_transition, source_transition as affinity_source_transition, actual_arrival_diagnostic, arrival_checks_evidence, actual_perception_candidate_binding, actual_caller_freeze_behavior, prerequisite_records as codec_prerequisites, qualification_dependencies_current, actual_codec_evidence
from prepare_delivery_trial_support_r1624 import prepare_delivery_source_transition
import support_diagnostic_trial_support_r1595 as _historical_support
sys.path.insert(0,str(CODEC_SUPPORT.parent))
from observer32_live_support import prerequisite_records as _a_codec_prerequisites


def codec_prerequisites():
    kept = _a_codec_prerequisites()
    budget = reference(MASTER_PATH.parent/'absolute_budget.json')
    current = _read_bound(budget)
    previous = kept['absolute_budget_evidence']
    names = ('absolute_task_growth_budget_bytes','ssd_available_floor_bytes',
        'minimum_available_before_start_bytes','monitor_period_sec')
    if (current['source_manifest'] != reference(MANIFEST)
            or current['authorization'] != reference(ACTIVE_CONTINUATION)
            or any(current[name] != previous[name] for name in names)):
        raise ValueError('B capacity receipt changes the declared A resource policy')
    kept.update(absolute_budget_plan=budget,
        absolute_budget_evidence=dict(previous,plan=budget))
    return kept


def _same_code_runtime_clone(original, **updates):
    environment=dict(original.__globals__)
    environment.update(updates)
    clone=FunctionType(original.__code__,environment,original.__name__,original.__defaults__,original.__closure__)
    clone.__kwdefaults__=original.__kwdefaults__
    clone.__annotations__=dict(original.__annotations__)
    if clone.__code__ is not original.__code__:
        raise ValueError('runtime audit clone changed original function code')
    return clone


_historical_actual_clock_publication_binding=actual_clock_publication_binding
_historical_actual_codec_evidence=actual_codec_evidence
actual_clock_publication_binding=_same_code_runtime_clone(
    _historical_actual_clock_publication_binding,SOURCE=MANIFEST)
actual_codec_evidence=_same_code_runtime_clone(
    _historical_actual_codec_evidence,SOURCE=MANIFEST,prerequisite_records=codec_prerequisites)

# Source and evidence routing for the single Observer32 factor.
def _read_bound(ref):
    return json.loads(checked_path(ref).read_bytes())


def _observer_archive():
    archive = reference(C/'observer32_source_plan_r1635/original_arrival_input_capture.py')
    original = _read_bound(reference(OBSERVER_BASELINE_MANIFEST))
    if archive['sha256'] != original['canonical_source_sha256'][str(OBSERVER_WRITER)]:
        raise ValueError('observer8 archive differs from its predecessor manifest')
    return archive


def _archived_observer_reference(path):
    """Resolve the old observer identity for historical predicates only."""
    if Path(path) == OBSERVER_WRITER:
        return dict(path=str(OBSERVER_WRITER), sha256=_observer_archive()['sha256'])
    return reference(path)


def _historical_observer_record(storage_binding, original_source):
    from simulation_validation.arrival_capture_selection import record_for_current_runtime

    result = record_for_current_runtime(storage_binding, original_source)
    current = _read_bound(reference(MANIFEST))
    selected = _read_bound(current['arrival_input_capture_record'])
    if result['source_files'] != selected['source_files']:
        raise ValueError('live arrival implementation differs from its selected record')
    result['source_files'][str(OBSERVER_WRITER)] = _observer_archive()['sha256']
    return result


def verify_observer32_trial():
    """Recompute the only source change and require the separately sealed 83 checks."""
    predecessor = reference(OBSERVER_BASELINE_MANIFEST)
    current = reference(MANIFEST)
    plan_ref = reference(HISTORICAL_OBSERVER_PLAN/'source_transition.json')
    plan = _read_bound(plan_ref)
    historical_plan_ref = reference(C/'observer32_source_plan_r1635/criteria.json')
    historical_plan = _read_bound(historical_plan_ref)
    offline_ref = reference(C/'observer32_validation_r1635/results.json')
    offline = _read_bound(offline_ref)
    offline_criteria = _read_bound(offline['criteria'])
    old = _read_bound(predecessor)
    active = _read_bound(current)
    record = active['arrival_input_capture_record']
    content = _read_bound(record)
    original_archive = _observer_archive()
    candidate_archive = historical_plan['candidate_archive']
    prior_ref = reference(C/'runtime_review_r1629/results.json')
    prior = _read_bound(prior_ref)
    if (prior_ref['sha256'] != '931645b6b936fe9c025eb98e100181e5c24d159f6b737d07bfd82d34c702995c'
            or prior['source_manifest'] != predecessor or prior['cleanup_complete'] is not True
            or prior['simulation_phase_success'] is not False or prior['all32_evidence_checks_passed'] is not False):
        raise ValueError('observed R1628 control outcome differs')
    if (plan['previous_manifest'] != predecessor or plan['source_manifest'] != current
            or plan['changed_sources'] != [str(OBSERVER_WRITER)]
            or plan['added_sources'] != [record['path']]
            or plan['original_archive'] != original_archive or plan['candidate_archive'] != candidate_archive
            or plan['closed_prior_task'] != prior_ref or plan['continuation'] != reference(ACTIVE_CONTINUATION)):
        raise ValueError('active Observer32 source plan differs from the declared single factor')
    if (offline_ref['sha256'] != '7373db05d3b052f4c0ce936f2f5b911cbfb51ebbc93e8978fcd9f9d83d8b5def'
            or offline['source_manifest'] != historical_plan['source_manifest']
            or MANIFEST.read_bytes() != checked_path(offline['source_manifest']).read_bytes()
            or offline_criteria['source_plan'] != historical_plan_ref
            or offline['collected'] != 83 or offline['executed'] != 83
            or offline['all_passed'] is not True or offline['exact_collected_test_coverage'] is not True
            or offline['full_task_accepted'] is not False
            or offline['hardware_connected'] is not False or offline['physical_steps'] != 0
            or any(offline[k] != 0 for k in ('failures', 'errors', 'skipped'))):
        raise ValueError('active Observer32 does not bind the exact completed isolated checks')
    restored = _read_bound(reference(C/'observer32_source_plan_r1635/restoration.json'))
    if (restored['reference_manifest'] != predecessor or restored['test_result'] != offline_ref
            or restored['canonical_restored'] != _archived_observer_reference(OBSERVER_WRITER)):
        raise ValueError('temporarily applied Observer32 source restoration receipt differs')
    official = _read_bound(old['arrival_input_capture_record'])
    old_source = checked_path(original_archive).read_bytes()
    new_source = checked_path(candidate_archive).read_bytes()
    if (old_source.count(b'maxsize=8') != 1 or old_source.count(b'queue_items=8') != 1
            or old_source.replace(b'maxsize=8', b'maxsize=32').replace(b'queue_items=8', b'queue_items=32') != new_source
            or OBSERVER_WRITER.read_bytes() != new_source):
        raise ValueError('active observer implementation differs beyond the two queue literals')
    official['source_files'][str(OBSERVER_WRITER)] = candidate_archive['sha256']
    expected = dict(old, arrival_input_capture_record=record,
        canonical_source_sha256={**old['canonical_source_sha256'],
            str(OBSERVER_WRITER):candidate_archive['sha256'], record['path']:record['sha256']})
    if content != official or active != expected:
        raise ValueError('observer-only runtime manifest transition differs')
    loader_ref = reference(C/'loader_provenance_component_r1644/results.json')
    loader = _read_bound(loader_ref)
    if (loader_ref['sha256'] != 'e44fc9dd0bb21f073d9d286a47d5b58fb0cfdc98ce8979d1c1659724b062e82e'
            or loader['passed'] is not True or loader['executed'] != 13 or loader['physical_steps'] != 0
            or loader['old_results_changed'] is not False):
        raise ValueError('history-aware loader review method evidence differs')
    return dict(before=predecessor, after=current, source_plan=plan_ref, changed=plan['changed_sources'],
        added=plan['added_sources'], removed=[], arrival_input_capture_record=record,
        original_archive=original_archive, candidate_archive=candidate_archive,
        offline_component=offline_ref, offline_checks_reexecuted=False, closed_prior_task=prior_ref,
        loader_history_checks=loader_ref, original_observer_queue_slots=8, observer_queue_slots=32,
        production_unchanged=True, physical_parameters_unchanged=True)


_historical_capacity_evidence = _historical_support.actual_capacity_evidence
_historical_actual_arrival_diagnostic = _historical_support.actual_arrival_diagnostic
_historical_actual_perception_binding = _historical_support.actual_perception_candidate_binding
_historical_actual_caller_freeze = _historical_support.actual_caller_freeze_behavior
_historical_actual_support = _historical_support.actual_support_diagnostic_evidence
historical_arrival_transition = _same_code_runtime_clone(
    _historical_support.historical_arrival_transition, reference=_archived_observer_reference)
_actual_arrival_diagnostic = _same_code_runtime_clone(_historical_actual_arrival_diagnostic, SOURCE=MANIFEST)
actual_perception_candidate_binding = _same_code_runtime_clone(_historical_actual_perception_binding, SOURCE=MANIFEST)
actual_caller_freeze_behavior = _same_code_runtime_clone(_historical_actual_caller_freeze, SOURCE=MANIFEST)
actual_support_diagnostic_evidence = _same_code_runtime_clone(_historical_actual_support, SOURCE=MANIFEST)


def actual_arrival_diagnostic(physics):
    transition = verify_observer32_trial()
    result = _actual_arrival_diagnostic(physics)
    config = _read_bound(result['configuration'])
    root = Path(physics)/'production_graph/perception_process'
    runtime = _read_bound(reference(root/'runtime.json'))
    pid = runtime.get('pid')
    if type(pid) is not int or pid <= 0:
        raise ValueError('arrival observer perception child PID unavailable')
    imported = reference(Path(physics)/('imports.%d.json'%pid))
    audit = _read_bound(imported)
    hits = [row for row in audit['sources'] if row.get('path') == str(OBSERVER_WRITER)]
    source = reference(OBSERVER_WRITER)
    if (audit.get('pid') != pid or audit['complete'] is not True or audit['violations']
            or not hits or any(row['category'] != 'project'
                or row['sha256'] != row['expected_sha256'] or row['sha256'] != source['sha256'] for row in hits)):
        raise ValueError('actual child did not import the selected Observer32 byte revision')
    if (result['record'] != transition['arrival_input_capture_record']
            or config.get('observer_source') != source or config.get('queue_items') != 32
            or config.get('maximum_pending_bytes') != 64*1024**2
            or config.get('maximum_total_array_bytes') != 512*1024**2):
        raise ValueError('actual arrival observer queue or byte bound differs')
    return dict(result, queue_items=32, predecessor_queue_items=8, source_transition=transition,
        actual_perception_child_import_audit=imported, whole_task_speedup_claimed=False)


def actual_capacity_evidence(physics):
    """Apply original accounting to this run's exact sampler, launch and frozen budget."""
    policy_ref = reference(MASTER_PATH.parent/'absolute_budget.json')
    policy = _read_bound(policy_ref)
    launch_ref = reference(LAUNCH_ROOT/'criteria.json')
    launch = _read_bound(launch_ref)
    master = _read_bound(MASTER_REF)
    resource_root = Path(CASE['load_output'])
    criteria_ref = reference(resource_root/'criteria.json')
    criteria = _read_bound(criteria_ref)
    result_ref = reference(resource_root/'results.json')
    result = _read_bound(result_ref)
    start = launch['absolute_budget_start_available_bytes']
    stop = launch['absolute_budget_stop_available_bytes']
    growth_budget = policy['absolute_task_growth_budget_bytes']
    floor = policy['ssd_available_floor_bytes']
    admission = policy['minimum_available_before_start_bytes']
    if (policy['source_manifest'] != reference(MANIFEST)
            or growth_budget != 7*1024**3 or floor != 11*1024**3//2 or admission != 25*1024**3//2
            or type(start) is not int or start < admission or stop != max(floor,start-growth_budget)
            or launch['absolute_budget_plan'] != policy_ref or master['absolute_budget_plan'] != policy_ref
            or launch['batch_plan'] != MASTER_REF):
        raise ValueError('actual launch absolute admission or stop line differs')
    if (criteria.get('helper') != result.get('helper') or criteria['helper'] != master['load_helper']
            or criteria.get('physics_output') != str(physics) or criteria.get('period_sec') != 2
            or criteria.get('samples') != 1000 or criteria.get('storage_reserve_bytes') != floor
            or criteria.get('physical_state_modified') is not False
            or result.get('physical_steps_executed_by_sampler') != 0 or result.get('owned_worker_seen') is not True
            or result.get('end_reason') != 'owned_task_stopped'):
        raise ValueError('resource observer did not span the owned task without stepping')
    for item in (criteria,result):
        if (item.get('batch_plan') != MASTER_REF or item.get('absolute_budget_plan') != policy_ref
                or item.get('launch_criteria') != launch_ref or item.get('launch_available_bytes') != start
                or item.get('stop_available_bytes') != stop or item.get('unit') != TASK
                or item.get('resource_stop_is_not_hard_byte_ceiling') is not True):
            raise ValueError('actual resource observer policy/launch binding differs')
    samples_ref = reference(resource_root/'samples.jsonl')
    rows = [json.loads(line) for line in checked_path(samples_ref).read_bytes().splitlines() if line]
    if not rows or len(rows) != result.get('samples'):
        raise ValueError('resource observer sample count differs')
    minimum, growth = start, 0
    for i,row in enumerate(rows):
        available = row['ssd_free_bytes']
        if (type(available) is not int or available < 0 or row['index'] != i
                or row['stop_available_bytes'] != stop
                or row['global_growth_bytes_since_launch'] != max(0,start-available)
                or row['resource_limit_reached'] is not (available<=stop)
                or row['resource_limit_reached'] is not False or row['resource_stop_written'] is not False):
            raise ValueError('resource stop line crossed or sampling accounting differs')
        minimum, growth = min(minimum,available), max(growth,max(0,start-available))
    if (result['resource_limit_reached'] is not False
            or result['minimum_available_bytes_observed'] != minimum
            or result['maximum_global_growth_observed_bytes'] != growth):
        raise ValueError('resource observer extrema or outcome differ')
    return dict(policy=policy_ref, criteria=criteria_ref,result=result_ref,samples=samples_ref,
        sample_count=len(rows),minimum_available_bytes_observed=minimum,maximum_global_growth_observed_bytes=growth,
        stop_available_bytes=stop,period_sec=2,resource_limit_reached=False,
        filesystem_growth_includes_unrelated_writers=True,resource_stop_is_not_hard_byte_ceiling=True,
        old_relative_disk_gate_passed=False,old_relative_gate_failure_preserved=True)


actual_codec_evidence = _same_code_runtime_clone(
    _historical_actual_codec_evidence, SOURCE=MANIFEST, prerequisite_records=codec_prerequisites,
    actual_capacity_evidence=actual_capacity_evidence)


def active_arm_owner_verifier(module):
    """Retain the exact ARM predicates with the separately reviewed PREPARE bytes."""
    stage = prepare_transition_exact()
    prior = _read_bound(reference(QUALIFICATION_SOURCE))['canonical_source_sha256']
    active = _read_bound(reference(MANIFEST))['canonical_source_sha256']
    pins = dict(module.SOURCES)
    reviewed = {
        'worker': 'c4781cf057538c02ed3b8c16442580b574c0cd2c0659cb0fb4a22fb61e506850',
        'graph': '9ccce216abf041c8d37dec91c27f117e3ea9d385b50193a1f196af6cb9eb194d',
    }
    if len(pins) != 9:
        raise ValueError('original ARM source role inventory differs')
    for role,(relative, old_sha) in pins.items():
        name = str(W/relative)
        if prior[name] != old_sha or reference(name)['sha256'] != active[name]:
            raise ValueError('ARM original or actual source binding differs: '+role)
        if role in reviewed:
            if (stage['archive'][name]['sha256'] != old_sha
                    or active[name] != reviewed[role]
                    or {item['path']:item['sha256'] for item in stage['changed']}[name] != reviewed[role]):
                raise ValueError('ARM source not the exact reviewed PREPARE wiring: '+role)
        elif active[name] != old_sha:
            raise ValueError('unchanged ARM source role differs: '+role)
    current_pins = {role:(relative, reviewed.get(role,old_sha))
        for role,(relative,old_sha) in pins.items()}
    validate = _same_code_runtime_clone(module.validate_owner_evidence,SOURCES=current_pins)
    return _same_code_runtime_clone(module.verify_arm_owner_steps,SOURCES=current_pins,
        validate_owner_evidence=validate)


# Original historical caller transition; route only the obsolete observer byte
# identity to its declared archive. Current runtime evidence uses its own refs.
need = _historical_support.need
read = _historical_support.read
declared_delta = _historical_support.declared_delta
codec_current_binding = _historical_support.codec_current_binding
ARRIVAL_SOURCE = _historical_support.ARRIVAL_SOURCE
CALLER_SOURCE = _historical_support.CALLER_SOURCE

def caller_source_transition():
    historical_arrival_transition()
    transition=declared_delta(ARRIVAL_SOURCE,CALLER_SOURCE,CALLER_PLAN,live=True)
    old=read(reference(ARRIVAL_SOURCE));new=read(reference(CALLER_SOURCE));plan=read(reference(CALLER_PLAN))
    need(set(transition['changed'])=={str(W/'simulation_validation/perception_process.py')},
        'caller wiring changed another existing runtime file')
    ignored={'canonical_source_sha256','retained_runtime_source_bindings','arrival_input_capture_record',
             'perception_candidate_record','sensor_stream_codec_record'}
    need({k:v for k,v in old.items() if k not in ignored}=={k:v for k,v in new.items() if k not in ignored},
        'caller source changed unrelated selection or metadata')
    codec_current_binding()
    from simulation_validation.perception_candidate_selection import record_for_current_runtime
    candidate_ref=new['perception_candidate_record'];candidate=read(candidate_ref)
    need(candidate_ref==plan['perception_candidate_record']
         and candidate_ref==reference(CALLER_PLAN.parent/'perception_candidate_record.json')
         and candidate==record_for_current_runtime(plan['storage_binding']),
        'fixed caller candidate source/proof binding differs')
    record_ref=new['arrival_input_capture_record'];record=read(record_ref)
    observer_record = _historical_observer_record
    need(record_ref==plan['arrival_input_capture_record']
         and record_ref==reference(CALLER_PLAN.parent/'arrival_input_capture_record.json')
         and record==observer_record(plan['storage_binding'],candidate['candidate_source']),
        'observer is not bound to the actual selected caller')
    for name in ('arrival_input_capture.py','arrival_capture_selection.py'):
        path=str(W/'simulation_validation'/name)
        need(new['canonical_source_sha256'][path]==old['canonical_source_sha256'][path]==_archived_observer_reference(path)['sha256'],
            'caller comparison changed observer implementation')
    need(plan.get('maximum_complete_task_entries')==1 and plan.get('automatic_retry') is False
         and plan.get('automatic_tuning') is False and plan.get('default_enabled') is False
         and plan.get('observer_implementation_and_limits_unchanged') is True
         and plan.get('original_geometry_ownership_clock_and_deadline_checks_retained') is True,
        'caller finite single-factor scope differs')
    return dict(transition,arrival_record=record_ref,perception_candidate_record=candidate_ref,
        retained_observer_archive=_observer_archive(),
        operational_codec_remount=codec_current_binding())

# The historical affinity helper must follow the same archived caller binding.
# Its original predicate code and all other helper globals stay pinned.
affinity_source_transition = _same_code_runtime_clone(
    _historical_support.source_transition, caller_source_transition=caller_source_transition)


COMPLETION_SOURCE = C/'source_manifest_r1341.json'
LOADER_SOURCE = C/'source_manifest_r1387.json'
LOADER_TEST_SOURCE = C/'source_manifest_r1398.json'
LOADER_PROBE_SOURCE = C/'source_manifest_r1401.json'
LOADER_PLAN = C/'production_loader_plan_r1386/criteria.json'
LOADER_CORRECTION_PLAN = C/'production_loader_test_correction_r1398/criteria.json'
LOADER_PROBE_CORRECTION_PLAN = C/'production_loader_probe_correction_r1401/criteria.json'
WORKER_FIXTURE_CORRECTION_PLAN = C/'worker_prefix_test_correction_r1403/criteria.json'
SOURCE_CORRECTIONS = [
    (LOADER_CORRECTION_PLAN, LOADER_SOURCE, LOADER_TEST_SOURCE, W/'simulation_validation/test_production_candidate_loader.py'),
    (LOADER_PROBE_CORRECTION_PLAN, LOADER_TEST_SOURCE, LOADER_PROBE_SOURCE, W/'.runtime/simulation_resume_r1017/production_loader_real_probe_r1388.py'),
    (WORKER_FIXTURE_CORRECTION_PLAN, LOADER_PROBE_SOURCE, RETAINED_COMMON_SOURCE, W/'simulation_validation/test_graph_ipc_wall_budget.py'),
]
LOADER_CHECKS = C/'production_loader_checks_r1404/results.json'
QUALIFICATION_ROOT = C/'affinity_requalification_r1523'
USER_PAUSE_DEADLINE = None
LOADER_CHECK_RUNNER = W/'.runtime/simulation_resume_r1017/run_production_loader_tests_r1388.py'
LOADER_REAL_PROBE = W/'.runtime/simulation_resume_r1017/production_loader_real_probe_r1388.py'
RENDER = RENDER_UNIT = LINK = None
R5_POLICY = dict(schema=1, name='source_time_functional_30s_v1', warm_frame_wall_budget_sec=30.)
STOP_HELPER = W/'.runtime/simulation_resume_r1017/render_stop_owned_r1092.py'
STOP_SHA256 = '779ffea341645ac1eeeedbae0878f62b11a9d212e69b2ef1180b461286d74e94'


def configure_case(case_id):
    global MASTER_REF, CASE, LAUNCH_ROOT, LINK, RENDER, P, G, TASK, RENDER_UNIT, RUNTIME_PLAN, REVIEW_OUTPUT, PREVIOUS_REVIEW_REF
    MASTER_REF=reference(MASTER_PATH)
    master=json.loads(checked_path(MASTER_REF).read_bytes())
    timed_pause=verify_resume_request()
    if (master.get('timed_pause_request')!=timed_pause['reference']
            or master.get('new_user_deadline')!=USER_PAUSE_DEADLINE):
        raise ValueError('master must retain the new explicit resume with no expired deadline')
    if (master.get('schema')!=1 or master.get('source_manifest')!=reference(MANIFEST)
            or master.get('user_resume')!=reference(C/'resume_r1513/authorization.json')
            or master.get('maximum_complete_task_entries')!=1 or master.get('automatic_retry') is not False
            or master.get('stop_on_infrastructure_failure') is not True
            or master.get('manual_case_launch_only') is not True
            or not isinstance(master.get('cases'),list)
            or [x.get('case_id') for x in master['cases']]!=['B'] or case_id!='B'):
        raise ValueError('new bounded single-case production candidate plan/source contract differs')
    CASE=master['cases'][0]
    expected=dict(launch_root=str(C/'observer32_withheld_B_r1658'),
        link_root=str(C/'link_r1659'),render_root=str(C/'render_task_r1660'),
        task_name='observer32_withheld_B_r1661',task_unit='simulation-observer32-withheld-b-r1661.service',
        render_unit='simulation-render-data-r1660.service',review_output=str(C/'runtime_review_r1661'),
        load_unit='simulation-observer32-withheld-b-load-r1662.service',load_output=str(C/'performance_r1662'),
        runtime_plan=str(MASTER_PATH.parent/'runtime_criteria.json'),
        review_helper=str(REVIEWER))
    if any(CASE.get(k)!=v for k,v in expected.items()):
        raise ValueError('new single-case owner/path identities differ')
    owner = _read_bound(reference(MASTER_PATH.parent/'owner_binding.json'))
    runtime_ref = reference(Path(CASE['runtime_plan']))
    if (master.get('review_helper') != reference(REVIEWER) or owner.get('batch_plan') != MASTER_REF
            or owner.get('runtime_plan') != runtime_ref or owner.get('source_manifest') != reference(MANIFEST)):
        raise ValueError('frozen live observer reviewer or owner binding differs')
    transition = verify_observer32_trial()
    resume_ref = reference(ACTIVE_CONTINUATION)
    authorization = _read_bound(resume_ref)
    if (authorization['explicit_resume'] is not True or authorization['source_manifest'] != transition['before']
            or authorization['new_user_deadline'] is not None or authorization['timed_pause_request'] is not None
            or authorization['hardware_connected'] is not False or authorization['lift_tested'] is not False
            or authorization['automatic_resume'] is not False or authorization['legacy_resume'] != timed_pause['resume']):
        raise ValueError('explicit current user continuation evidence differs')
    for document in (master,_read_bound(runtime_ref)):
        if (document.get('arrival_source_plan') != transition['source_plan']
                or document.get('arrival_checks') != transition['offline_component']
                or document.get('arrival_input_capture_record') != transition['arrival_input_capture_record']
                or document.get('observer32_control_review') != transition['closed_prior_task']
                or document.get('loader_history_checks') != transition['loader_history_checks']
                or document.get('selected_single_factor') != B_FACTOR
                or document.get('continuation') != resume_ref):
            raise ValueError('frozen current Observer32 trial evidence differs')
    for key in ('launch_root','link_root','render_root','review_output'):
        path=Path(CASE[key])
        if path.parent!=C or path.resolve()!=path:
            raise ValueError('canonical direct campaign child required: '+key)
    for key in ('initial_scene','world_object'):
        checked_path(CASE[key])
    PREVIOUS_REVIEW_REF = reference(A_CONTROL_REVIEW)
    prior = verify_withheld_B_history(PREVIOUS_REVIEW_REF)
    if (CASE.get('previous_review') != PREVIOUS_REVIEW_REF['path']
            or master.get('baseline_review') != PREVIOUS_REVIEW_REF
            or _read_bound(runtime_ref).get('previous_run') != PREVIOUS_REVIEW_REF
            or CASE.get('initial_scene') != prior['initial_scene']
            or CASE.get('geometry_preflight') != prior['geometry_preflight']
            or CASE.get('world_object') != prior['world_object']):
        raise ValueError('B owner case lacks exact frozen geometry and completed same-source A control')
    if not isinstance(CASE.get('scene_case'),str) or not CASE['scene_case'] or not CASE.get('only_new_factor'):
        raise ValueError('predeclared scene/factor description required')
    LAUNCH_ROOT=Path(CASE['launch_root']);LINK=Path(CASE['link_root']);RENDER=Path(CASE['render_root'])
    TASK=CASE['task_unit'];RENDER_UNIT=CASE['render_unit'];RUNTIME_PLAN=Path(CASE['runtime_plan'])
    REVIEW_OUTPUT=Path(CASE['review_output']);P=LINK/'experiments'/CASE['task_name']/'physics';G=P/'production_graph'
    return master



def verify_withheld_B_history(control_ref):
    """Prove the frozen B input and distinguish earlier B results from this task."""
    control = _read_bound(control_ref)
    if (control_ref['path'] != str(A_CONTROL_REVIEW) or control_ref['sha256'] != A_CONTROL_REVIEW_SHA
            or control.get('case_id') != 'A' or control.get('source_manifest') != reference(MANIFEST)
            or control.get('simulation_phase_success') is not True
            or control.get('all32_evidence_checks_passed') is not True
            or control.get('cleanup_complete') is not True or control.get('review_error') is not None
            or len(control.get('checks',{})) != 32 or not all(control['checks'].values())
            or control.get('lift_tested') is not False or control.get('real_time_performance_accepted') is not False):
        raise ValueError('same-source A control did not seal all thirty-two independent checks')
    initial_ref = reference(B_INITIAL)
    preflight_ref = reference(B_PREFLIGHT)
    world_ref = reference(B_WORLD)
    initial = _read_bound(initial_ref)
    if (initial_ref['sha256'] != B_INPUT_SHA or preflight_ref['sha256'] != B_PREFLIGHT_SHA
            or world_ref['sha256'] != B_WORLD_SHA or initial['case_id'] != 'B'
            or initial.get('world_translation_m') != [0.,.010,0.]
            or initial.get('world_z_rotation_deg') != 0.
            or initial.get('real_mj_step_calls') != 0 or initial.get('blocked_step_attempts') != 0
            or initial.get('object_truth_to_algorithm') is not False
            or initial.get('model_parameters_unchanged') is not True
            or initial.get('world_object_configuration') != world_ref
            or initial.get('initial_collision_rejections') != []
            or initial.get('original_initial_scene') != reference(C/'rectangular_box_r873/box/catalog/centered_004/results.json')):
        raise ValueError('frozen initial B offset/world scope differs')
    checked_path(initial['initial_state'])
    old_B=[]
    for name,sha in [('runtime_review_r1357','3ca2b441672fa925c6ed1399b473ece80acadca718b70959fb965d7bfb3189be'),
                     ('runtime_review_r1415','061288a3c0fe20f55ac64ca8d41bc9e9240b704d7427a922f43d741b648ffc8f')]:
        old_ref=reference(C/name/'results.json')
        old=_read_bound(old_ref)
        if (old_ref['sha256'] != sha or old.get('case_id') != 'B' or old.get('simulation_phase_success') is not True
                or old.get('cleanup_complete') is not True or len(old.get('checks',{})) != 29
                or not all(old['checks'].values())):
            raise ValueError('historical B closure result/source attribution differs')
        old_B.append(dict(review=old_ref,source_manifest=old['source_manifest'],check_count=29))
    return dict(paired_same_source_A=control_ref, older_B_reviews=old_B, initial_scene=initial_ref,
        world_object=world_ref,geometry_preflight=preflight_ref,world_y_translation_mm=10,
        initial_pose_for_visibility=initial['initial_arm_joint_positions_rad'],
        source_and_policy_unchanged_from_A=True,
        older_B_results_counted_as_current_trial=False,known_historical_B_input_reused=True)


def verify_case_input_binding(read,actual_config,launch,render_session):
    """Bind actual private initialization to this declared case; never trust its label alone."""
    expected_initial=CASE['initial_scene'];expected_world=CASE['world_object']
    initial=json.loads(checked_path(expected_initial).read_bytes())
    if (initial.get('center_and_visibility_preflight_passed') is not True
            or initial.get('grasp_executed') is not False
            or initial.get('world_object_configuration')!=expected_world):
        raise ValueError('initial scene lacks actual private world/preflight binding')
    runtime=json.loads(checked_path(reference(RUNTIME_PLAN)).read_bytes())
    resume_ref=reference(C/'resume_r1513/authorization.json')
    if launch.get('previous_task')!=PREVIOUS_REVIEW_REF or runtime.get('previous_run')!=PREVIOUS_REVIEW_REF:
        raise ValueError('active predecessor references differ from actual predeclared review bytes')
    for record in (launch,runtime):
        if (record.get('case_id')!=CASE['case_id'] or record.get('batch_plan')!=MASTER_REF
                or record.get('user_resume')!=resume_ref or record.get('source_manifest')!=reference(MANIFEST)
                or record.get('timed_pause_request')!=verify_resume_request()['reference']
                or record.get('user_pause_deadline')!=USER_PAUSE_DEADLINE):
            raise ValueError('case/resume/source binding changed or expired deadline reused')
    if (render_session.get('case_id')!=CASE['case_id'] or render_session.get('batch_plan')!=MASTER_REF
            or render_session.get('scene_case')!=CASE['scene_case']
            or render_session.get('source_manifest')!=reference(MANIFEST)
            or render_session.get('physics_output')!=str(P)):
        raise ValueError('active renderer belongs to a different declared case')
    prior = verify_withheld_B_history(PREVIOUS_REVIEW_REF)
    paired_launch = _read_bound(reference(C/'observer32_full_r1647/criteria.json'))
    def normalized(argv):
        vector = list(argv)
        for flag in ('--output','--gpu-inference-channel','--render-session','--initial-scene'):
            option_once(vector,flag)
            vector[vector.index(flag)+1] = '<new-case>'
        return vector
    if (paired_launch['source_manifest'] != reference(MANIFEST)
            or normalized(launch['argv']) != normalized(paired_launch['argv'])
            or launch.get('selected_single_factor') != B_FACTOR
            or launch.get('declared_initial_scene') != prior['initial_scene']
            or launch.get('declared_world_object') != prior['world_object']):
        raise ValueError('same-source B run changed physical arguments besides the declared initial scene')
    command=read('command.json',required=True)
    for argv in (launch.get('argv'),command.get('command') if isinstance(command,dict) else None):
        option_once(argv,'--initial-scene',expected_initial['path'])
        option_once(argv,'--world-object',expected_world['path'])
        option_once(argv,'--rounds','1')
    round_config=read('round_00/configuration_criteria.json',required=True)
    for config in (actual_config,round_config):
        if (not isinstance(config,dict) or config.get('private_initial_scene')!=expected_initial
                or config.get('world_object')!=expected_world):
            raise ValueError('actual owner private initial scene/world differs from the declared case')
    geometry_ref=CASE.get('geometry_preflight')
    if CASE['case_id']=='A':
        if (geometry_ref is not None or expected_initial!=reference(C/'rectangular_box_r873/box/catalog/centered_004/results.json')
                or expected_world!=reference(C/'rectangular_box_r873/box/world.json')):
            raise ValueError('baseline must retain exact accepted original catalog/world')
        geometry_proof=dict(kind='retained_original_catalog_preflight',initial_scene=expected_initial)
    else:
        geometry=json.loads(checked_path(geometry_ref).read_bytes())
        if (geometry.get('schema')!=1 or geometry.get('kind')!='finite_private_initial_scene_preflight'
                or geometry.get('initial_scene')!=expected_initial or geometry.get('world_object')!=expected_world
                or geometry.get('real_mj_step_calls')!=0 or geometry.get('passed') is not True
                or geometry.get('base_source_manifest')!=reference(ENDPOINT_SOURCE)):
            raise ValueError('new initial scene lacks a genuine bound zero-step geometry preflight')
        geometry_manifest=json.loads(checked_path(geometry['source_manifest']).read_bytes())
        retained_sources=json.loads(ENDPOINT_SOURCE.read_bytes())['canonical_source_sha256']
        if any(geometry_manifest.get('canonical_source_sha256',{}).get(path)!=sha
               for path,sha in retained_sources.items()):
            raise ValueError('geometry preflight manifest replaced accepted runtime source bindings')
        geometry_source=geometry['source'];checked_path(geometry_source)
        if geometry_manifest.get('canonical_source_sha256',{}).get(geometry_source['path'])!=geometry_source['sha256']:
            raise ValueError('geometry builder source was not explicitly bound')
        geometry_iso_ref=geometry['isolation_result'];geometry_iso=json.loads(checked_path(geometry_iso_ref).read_bytes())
        if (geometry_iso.get('passed') is not True or geometry_iso.get('returncode')!=0
                or geometry_iso.get('source_manifest_sha256')!=geometry['source_manifest']['sha256']
                or geometry_iso.get('source_changed') or geometry_iso.get('import_violations')
                or geometry_iso.get('boundary_attempts')
                or geometry_iso.get('sandbox',{}).get('private_namespace_verified') is not True
                or geometry_iso.get('seccomp',{}).get('installed') is not True
                or geometry_iso.get('seccomp',{}).get('network_syscalls_permitted') is not False):
            raise ValueError('zero-step initial geometry isolation/source audit failed')
        current_sources=json.loads(MANIFEST.read_bytes())['canonical_source_sha256']
        audits=sorted(checked_path(geometry_iso_ref).parent.glob('imports.*.json'))
        if not audits or len(audits)!=geometry_iso.get('imported_source_audits'):
            raise ValueError('retained geometry actual import audits missing')
        for audit_path in audits:
            audit=json.loads(audit_path.read_bytes())
            if audit.get('complete') is not True or audit.get('violations'):
                raise ValueError('retained geometry import audit incomplete')
            for source in audit.get('sources',[]):
                if source.get('category')=='project':
                    path=source['path'];sha=source['sha256']
                    if (sha!=source.get('expected_sha256') or reference(path)['sha256']!=sha
                            or geometry_manifest['canonical_source_sha256'].get(path)!=sha):
                        raise ValueError('retained geometry actual imported source changed')
                    if path!=geometry_source['path'] and current_sources.get(path)!=sha:
                        raise ValueError('retained geometry dependency differs from current correction source')
        geometry_proof=dict(result=geometry_ref,source=geometry_source,isolation=geometry_iso_ref,
            source_manifest=geometry['source_manifest'],real_mj_step_calls=0)
    return dict(case_id=CASE['case_id'],batch_plan=MASTER_REF,user_resume=resume_ref,
        initial_scene=expected_initial,world_object=expected_world,scene_case=CASE['scene_case'],
        geometry_preflight=geometry_proof,only_new_factor=CASE['only_new_factor'],previous_review=PREVIOUS_REVIEW_REF,
        actual_B_input_and_unchanged_A_argument_binding=prior,
        active_runtime_plan=reference(RUNTIME_PLAN),actual_source_clocks_and_thresholds_changed=False)


def inactive(info):
    return info.get('ActiveState') in ('inactive', 'failed') and info.get('MainPID') == '0'


def identity(pid):
    proc = Path('/proc')/str(pid)
    raw = (proc/'cmdline').read_bytes()
    return (raw.decode().rstrip('\0').split('\0'),
        int((proc/'stat').read_text().rsplit(')', 1)[1].split()[19]),
        hashlib.sha256(raw).hexdigest())


def close_exact(unit, module, session):
    row = dict(unit=unit, attempted=False, before=unit_info(unit))
    try:
        before = row['before']
        if before.get('ActiveState') not in ('active', 'activating', 'deactivating'):
            row['after'] = unit_info(unit)
            return row
        if module not in before.get('ExecStart', '') or str(session) not in before.get('ExecStart', ''):
            raise ValueError('ExecStart does not identify this owned activation')
        pid = int(before.get('MainPID', '0'))
        if pid <= 0:
            raise ValueError('active unit lacks a verifiable owner PID')
        bound = identity(pid)
        argv = bound[0]; index = argv.index('-m')
        if (argv[index+1:index+3] != [module, 'run']
                or argv[argv.index('--session')+1] != str(session)):
            raise ValueError('live module/session argv differs')
        if unit_info(unit).get('MainPID') != str(pid) or identity(pid) != bound:
            raise ValueError('owner changed before stop')
        row.update(attempted=True, owner=dict(pid=pid, start_ticks=bound[1], argv_sha256=bound[2]))
        stopped = subprocess.run(['systemctl', '--user', 'stop', unit],
            capture_output=True, text=True, timeout=20)
        row.update(returncode=stopped.returncode, stdout=stopped.stdout, stderr=stopped.stderr)
        if stopped.returncode:
            row['error'] = 'owned service stop returned nonzero'
    except (OSError, ValueError, IndexError, subprocess.SubprocessError) as exc:
        row['error'] = type(exc).__name__+': '+str(exc)
    row['after'] = unit_info(unit)
    return row


def positive_int(value):
    return type(value) is int and value > 0


def original_message_decoders(source_manifest=MANIFEST):
    """Pure generated messages only; importing these opens no ROS transport."""
    for directory in (W/'devel/lib/python3/dist-packages', Path('/opt/ros/noetic/lib/python3/dist-packages')):
        if str(directory) not in sys.path:
            sys.path.insert(0, str(directory))
    from alicia_d_driver.msg import PhysicalReferenceState
    from alicia_d_driver.srv import SetPhysicalReferenceRequest
    from control_msgs.msg import FollowJointTrajectoryActionGoal
    from moveit_msgs.msg import RobotTrajectory
    from sensor_msgs.msg import JointState
    types = dict(state=PhysicalReferenceState, template=SetPhysicalReferenceRequest,
                 action=FollowJointTrajectoryActionGoal, trajectory=RobotTrajectory,joint=JointState)
    frozen = json.loads(Path(source_manifest).read_bytes())['canonical_source_sha256']
    sources = {name: reference(inspect.getsourcefile(cls)) for name, cls in types.items()}
    for name in ('state', 'template'):
        ref = sources[name]
        if frozen.get(ref['path']) != ref['sha256']:
            raise ValueError('original generated message decoder differs from manifest: '+name)
    return types, sources


def message_bytes(message):
    stream = io.BytesIO()
    message.serialize(stream)
    return stream.getvalue()


def decode_original_message(kind, raw, decoders):
    """Reject trailing bytes and any generated serializer/deserializer mismatch."""
    if type(raw) is not bytes or not raw:
        raise ValueError('nonempty original message bytes required')
    value = decoders[kind]()
    value.deserialize(raw)
    if message_bytes(value) != raw:
        raise ValueError('original typed message roundtrip differs: '+kind)
    return value


def close_render_reviewed():
    row = dict(unit=RENDER_UNIT, attempted=False, before=unit_info(RENDER_UNIT))
    try:
        if reference(STOP_HELPER)['sha256'] != STOP_SHA256:
            raise ValueError('reviewed render shutdown helper changed; no stop authorized')
        spec = importlib.util.spec_from_file_location('reviewed_render_stop_r1157', STOP_HELPER)
        helper = importlib.util.module_from_spec(spec); spec.loader.exec_module(helper)
        row['helper'] = reference(STOP_HELPER)
        if inactive(row['before']):
            summaries = helper._summaries(RENDER/'broker')
            if summaries is None: raise ValueError('stopped render lacks original shutdown summaries')
            row.update(already_stopped=True, summaries=summaries)
        else:
            stopped = helper.stop_render_owned(RENDER_UNIT, RENDER/'session.json', RENDER/'broker', timeout_sec=8.)
            row.update(attempted=stopped.get('signal_sent', False), owned_stop=stopped)
            if not stopped.get('complete'):
                raise ValueError('owned graceful render shutdown incomplete; no group-stop fallback')
    except Exception as exc:
        row['error'] = type(exc).__name__+': '+str(exc)
    row['after'] = unit_info(RENDER_UNIT)
    return row


# Additional R1288 audit is independent of all retained physical predicates.
FINGER_POLICY='dynamic_closure_measurement_v1'
FINGER_PLAN=C/'finger_policy_plan_r1262/criteria.json'
FINGER_CHECKS=C/'finger_policy_checks_r1264b/results.json'
FINGER_CONTROLS_PLAN=C/'finger_policy_controls_plan_r1265/criteria.json'
FINGER_CONTROLS=C/'finger_policy_controls_r1266/results.json'
GRIPPER_SOURCE=C/'source_manifest_r1248.json'
RESPONSE_SOURCE=C/'source_manifest_r1260.json'
FINGER_SOURCE=C/'source_manifest_r1263.json'
ENDPOINT_SOURCE=C/'source_manifest_r1281.json'
COMPLETION_PLAN=C/'completion_source_poll_plan_r1340/criteria.json'
COMPLETION_CHECKS=C/'completion_source_poll_checks_r1342/results.json'


def source_delta(before,after,*,changed,added,archived=None):
    a=json.loads(checked_path(reference(before)).read_bytes())
    b=json.loads(checked_path(reference(after)).read_bytes())
    old=a['canonical_source_sha256'];new=b['canonical_source_sha256']
    actual_added=set(new)-set(old)
    actual_changed={p for p in old if p in new and old[p]!=new[p]}
    if (set(old)-set(new) or actual_added!=set(added) or actual_changed!=set(changed)
            or a.get('production_unchanged') is not True or b.get('production_unchanged') is not True):
        raise ValueError('exact no-removal source transition differs: '+str(before)+' -> '+str(after))
    verified={}
    for path in actual_added|actual_changed:
        candidate=(archived or {}).get(path,Path(path))
        if reference(candidate)['sha256']!=new[path]:
            historical=revision_archive_sources(after,reference=reference,checked_path=checked_path)
            if path in historical and reference(historical[path])['sha256']==new[path]:
                candidate=historical[path]
        verified[path]=reference(candidate)
        if verified[path]['sha256']!=new[path]:
            raise ValueError('current/archived source differs from frozen transition file: '+path)
    return dict(before=reference(before),after=reference(after),changed=sorted(actual_changed),
        added=sorted(actual_added),removed=[],production_unchanged=True,verified_sources=verified)


def finger_source_lineage():
    diagnostic={str(W/'simulation_validation/finger_response_diagnostic.py')}
    runtime={str(W/'simulation_validation'/n) for n in ('a_physics_worker.py','a_physics_run.py')}
    additions={str(W/'simulation_validation'/n) for n in (
        'closure_finger_tracking.py','test_closure_finger_tracking.py',
        'test_closure_finger_hard_guards.py','finger_policy_controls.py')}
    first=source_delta(GRIPPER_SOURCE,RESPONSE_SOURCE,changed=set(),added=diagnostic)
    archived={p:C/'endpoint_exit_plan_r1280/before'/Path(p).name for p in runtime}
    second=source_delta(RESPONSE_SOURCE,FINGER_SOURCE,changed=runtime,added=additions,archived=archived)
    changed={str(W/'simulation_validation'/n) for n in (
        'a_physics_worker.py','a_physics_run.py','production_sensor_graph.py','graph_process.py')}
    if not ENDPOINT_ADDED_NAMES:raise ValueError('exact new endpoint helper/test inventory not configured')
    added={str(W/'simulation_validation'/n) for n in ENDPOINT_ADDED_NAMES}
    old_archive={str(W/'simulation_validation'/n):C/'completion_source_poll_plan_r1340/before'/n for n in ('a_physics_run.py','a_physics_worker.py','production_sensor_graph.py')}
    third=source_delta(FINGER_SOURCE,ENDPOINT_SOURCE,changed=changed,added=added,archived=old_archive)
    plan=json.loads(checked_path(reference(ENDPOINT_PLAN)).read_bytes())
    if (plan.get('previous_manifest')!=reference(FINGER_SOURCE)
            or set(plan.get('changed_sources',[]))!=changed or set(plan.get('added_sources',[]))!=added):
        raise ValueError('exact terminal source plan delta differs')
    old=json.loads(FINGER_SOURCE.read_bytes())['canonical_source_sha256']
    new=json.loads(ENDPOINT_SOURCE.read_bytes())['canonical_source_sha256']
    for item in plan['proposed_files']:
        path=item['target']; proposal=checked_path(item['proposal'])
        if (item.get('previous_sha256')!=old.get(path) or reference(proposal)['sha256']!=new.get(path)):
            raise ValueError('declared endpoint proposal/source bytes differ')
        if path in changed and reference(C/'endpoint_exit_plan_r1280/before'/Path(path).name)['sha256']!=old[path]:
            raise ValueError('original1263 runtime archive differs')
    new_changed={str(W/'simulation_validation'/n) for n in ('a_physics_run.py','a_physics_worker.py','production_sensor_graph.py')}
    new_added={str(W/'simulation_validation'/n) for n in ('completion_source_poll.py','test_completion_source_poll.py')}
    fourth_archive={str(W/'simulation_validation/production_sensor_graph.py'):
        C/'production_loader_plan_r1386/before/production_sensor_graph.py'}
    fourth=source_delta(ENDPOINT_SOURCE,COMPLETION_SOURCE,changed=new_changed,added=new_added,archived=fourth_archive)
    completion=json.loads(checked_path(reference(COMPLETION_PLAN)).read_bytes())
    current=json.loads(COMPLETION_SOURCE.read_bytes())['canonical_source_sha256']
    if (completion.get('previous_manifest')!=reference(ENDPOINT_SOURCE)
            or set(completion['changed_sources'])!=new_changed or set(completion['added_sources'])!=new_added):
        raise ValueError('completion correction exact source transition differs')
    for item in completion['proposed_files']:
        if (item.get('previous_sha256')!=new.get(item['target'])
                or reference(checked_path(item['proposal']))['sha256']!=current.get(item['target'])):
            raise ValueError('completion proposal source differs')
    fifth=production_source_transition(campaign=C,workspace=W,current_manifest=LOADER_SOURCE,
        reference=reference,checked_path=checked_path,source_delta=source_delta)
    corrections=[production_fixture_correction_transition(stage,reference=reference,
        checked_path=checked_path,source_delta=source_delta) for stage in SOURCE_CORRECTIONS]
    return dict(transitions=[first,second,third,fourth,fifth['transition'],
            *[proof['transition'] for proof in corrections],failed_storage_transition(),codec_source_transition(),historical_arrival_transition(),caller_source_transition(),affinity_source_transition(),clock_source_transition(),diagnostic_source_transition(),prepare_transition_exact(),verify_observer32_trial()],
        production_loader_transition=fifth,production_fixture_corrections=corrections,
        retained_gripper_source=reference(GRIPPER_SOURCE),
        retained_gripper_checks=reference(C/'gripper_clock_checks_r1248/results.json'),
        retained_finger_source=reference(FINGER_SOURCE),retained_gripper_summary_rewritten=False,
        current_source=reference(MANIFEST))


def option_once(argv,name,expected=None):
    if not isinstance(argv,list) or argv.count(name)!=1:
        raise ValueError('exactly one original CLI option required: '+name)
    if expected is not None:
        i=argv.index(name)
        if i+1>=len(argv) or argv[i+1]!=str(expected):
            raise ValueError('CLI value differs: '+name)


class FingerTraceAudit:
    """Independently recompute from world qpos/ctrl; do not import Tracking."""
    def __init__(self,timestep):
        if type(timestep) not in (int,float) or not math.isfinite(timestep) or not 0.<timestep<=.02:
            raise ValueError('actual finite world timestep missing')
        self.dt=timestep;self.rows=0;self.closing=0;self.crossings=0;self.deferred=0
        self.phases=collections.Counter();self.first=None;self.peak=None;self.last=None

    def observe(self,row):
        self.rows+=1
        step=self.rows;sim=row['simulation_time_sec'];phase=row['phase'];m=row['measurement']
        q=m['joint_qpos'];ctrl=m['ctrl']
        if (type(row.get('real_mj_step_calls')) is not int or row['real_mj_step_calls']!=step
                or type(row.get('round_step')) is not int or row['round_step']!=step
                or type(row.get('cycle')) is not int or row['cycle']!=0
                or row.get('mode')!='live_mj_step'
                or type(sim) not in (int,float) or not math.isfinite(sim)
                or not math.isclose(sim,step*self.dt,rel_tol=1e-9,abs_tol=1e-8)
                or not isinstance(phase,str) or not phase
                or not isinstance(q,list) or len(q)!=8 or not isinstance(ctrl,list) or len(ctrl)!=8
                or any(type(v) not in (int,float) or not math.isfinite(v) for v in q+ctrl)):
            raise ValueError('actual world finger audit step/time/measurement binding differs')
        error=max(abs(q[i]-ctrl[i]) for i in (6,7))
        dynamic=phase in ('COMPLIANT_CLOSE','HOLDING');exceeded=error>.001
        expected=dict(physical_step=step,simulation_time_sec=sim,phase=phase,error_m=error,
            original_limit_m=.001,strict_predicate_exceeded=exceeded,measurement_only=dynamic,
            applied_finger_stop=bool(exceeded and not dynamic))
        recorded=m.get('closure_finger_tracking')
        if (not isinstance(recorded,dict) or set(recorded)!=set(expected)
                or any(type(recorded[k]) is not type(v) or recorded[k]!=v for k,v in expected.items())):
            raise ValueError('original per-step finger annotation differs from actual qpos/ctrl at step '+str(step))
        self.closing+=int(dynamic);self.crossings+=int(exceeded);self.deferred+=int(dynamic and exceeded)
        self.phases[phase]+=1
        if exceeded and self.first is None:self.first=dict(expected)
        if self.peak is None or error>self.peak['error_m']:self.peak=dict(expected)
        self.last=expected

    def expected_report(self,physical_steps,world):
        checked=world['checked_steps'];closing=world['closing_steps']
        full=self.rows==physical_steps
        agreed=self.rows==checked and self.closing==closing
        observed=self.crossings==0
        complete=self.rows>0 and full and agreed
        return dict(kind='independent_dynamic_closure_finger_error_measurement',policy=FINGER_POLICY,
            original_limit_m=.001,measurement_only_phases=['COMPLIANT_CLOSE','HOLDING'],
            checked_steps=self.rows,closing_steps=self.closing,actual_physical_steps=physical_steps,
            world_checked_steps=checked,world_closing_steps=closing,complete_physical_row_coverage=full,
            world_count_agreement=agreed,phase_counts=dict(self.phases),first_crossing=self.first,
            peak_error_sample=self.peak,last_sample=self.last,strict_exceeding_steps=self.crossings,
            measurement_only_exceeding_steps=self.deferred,
            observed_finger_predicate_passed=observed,
            counterfactual_strict_finger_predicate_passed=(False if not observed else True if complete else None),
            counterfactual_finger_failure_code=None if observed else 'FINGER_TRACKING_ERROR',
            stability_qualification_eligible=complete and observed,
            contact_verified=False,endpoint_issued=False,simulation_phase_success=None,
            hardware_connected=False,full_task_success=None,lift_tested=False)


def verify_physical_controls_schema(document,isolation,plan_ref,manifest):
    study=json.loads(checked_path(plan_ref).read_bytes())
    expected_cases=[
        dict(name='W_withheld_box28_yaw5_open45',initialization='synthetic_heldout',expected_loaded=True),
        dict(name='N_no_actuation_open50',initialization='recorded_snapshot',expected_loaded=False),
        dict(name='N_displaced_target_y010',initialization='synthetic_displaced',expected_loaded=False),
        dict(name='P_original_positive',initialization='recorded_snapshot',expected_loaded=True)]
    if (study.get('kind')!='finite_closure_policy_controls' or study.get('prepared') is not True
            or study.get('max_cases')!=4 or study.get('max_wall_sec')!=60
            or study.get('max_total_steps')!=4000 or study.get('max_steps_per_case')!=1000
            or study.get('case_horizon_sec')!=2. or study.get('cases')!=expected_cases
            or study.get('source_manifest')!=manifest or study.get('candidate_checks')!=reference(FINGER_CHECKS)
            or study.get('source')!=reference(W/'simulation_validation/finger_policy_controls.py')
            or study.get('partial_and_priority_addendum')!=reference(C/'finger_policy_plan_r1262/partial_and_priority_addendum.json')
            or study.get('all_other_physical_guards_hard') is not True
            or study.get('static_1mm_measurements_retained') is not True
            or study.get('model_qualification') is not False or study.get('endpoint_issued') is not False
            or study.get('automatic_retry') is not False or study.get('complete_task_trials')!=0
            or study.get('policy_plan')!=reference(FINGER_PLAN)):
        raise ValueError('frozen finite four-control plan/scope differs')
    policy=json.loads(checked_path(reference(FINGER_PLAN)).read_bytes())
    original=json.loads(checked_path(policy['exact_reproduction_and_physical_contrast']).read_bytes())
    if (original.get('diagnostic_complete') is not True or original.get('baseline_reproduced') is not True
            or original.get('criteria')!=study.get('original_diagnostic_plan')):
        raise ValueError('physical controls do not bind the exact successful diagnostic source snapshot')
    checked_path(study['original_diagnostic_plan'])
    if (document.get('kind')!='finite_closure_policy_controls' or document.get('criteria')!=plan_ref
            or document.get('policy_plan')!=reference(FINGER_PLAN)
            or document.get('original_diagnostic_plan')!=study['original_diagnostic_plan']
            or document.get('diagnostic_complete') is not True or document.get('baseline_reproduced') is not True
            or document.get('physical_control_expectations_met') is not True or document.get('failure') is not None
            or document.get('total_physical_steps')!=4000
            or document.get('complete_task_trials')!=0 or document.get('hardware_connected') is not False
            or document.get('lift_tested') is not False or document.get('simulation_phase_success') is not None
            or document.get('full_task_success') is not None or document.get('qualification_passed') is not None
            or document.get('qpos_writes_after_initialization') is not False
            or document.get('engineering_error_observational_only') is not True
            or document.get('first_1mm_crossing_is_not_a_qualification_pass') is not True
            or type(document.get('wall_sec')) not in (int,float) or not math.isfinite(document['wall_sec'])
            or not 0.<document['wall_sec']<=60.):
        raise ValueError('four physical controls failed their declared finite/component-only outcome')
    if (isolation.get('passed') is not True or isolation.get('returncode')!=0
            or isolation.get('source_changed') or isolation.get('import_violations') or isolation.get('boundary_attempts')
            or isolation.get('source_manifest_sha256')!=manifest['sha256']):
        raise ValueError('physical controls source/isolation audit incomplete')
    command_path=FINGER_CONTROLS.parent/'command.json'
    command=json.loads(checked_path(reference(command_path)).read_bytes())
    if command.get('manifest_sha256')!=manifest['sha256'] or command.get('manifest')!=manifest['path']:
        raise ValueError('physical controls actual command/current source differs')
    option_once(command.get('command'),'--criteria',str(FINGER_CONTROLS_PLAN))
    if 'simulation_validation.finger_policy_controls' not in command['command']:
        raise ValueError('physical controls wrong source module')
    diagnostic_sealing=verify_finger_trace_sealing(C/'finger_response_r1261',RESPONSE_SOURCE,'A_original_50Hz_08sec')
    controls_sealing=verify_finger_trace_sealing(FINGER_CONTROLS.parent,Path(manifest['path']),'P_original_positive')
    from simulation_validation.closure_phase import loaded_opposed_contact
    cases=document.get('cases')
    if not isinstance(cases,list) or len(cases)!=4:raise ValueError('exactly four frozen physical controls required')
    for case,expected in zip(cases,expected_cases):
        if (any(case.get(k)!=v or type(case.get(k)) is not type(v) for k,v in expected.items())
                or type(case.get('physical_steps')) is not int or case['physical_steps']!=1000
                or case.get('diagnostic_complete') is not True
                or case.get('expected_contact_outcome_observed') is not True
                or case.get('termination')!='diagnostic_horizon_completed'
                or type(case.get('simulated_sec')) not in (int,float)
                or not math.isclose(case['simulated_sec'],2.,rel_tol=1e-9,abs_tol=1e-8)
                or case.get('baseline_matched_steps')!=(131 if expected['name']=='P_original_positive' else 0)):
            raise ValueError('case identity/actual step/horizon/reproduction differs: '+expected['name'])
        trace=checked_path(controls_sealing['closed_traces'][case['name']]);checked_path(case['initial_state'])
        if trace.parent!=FINGER_CONTROLS.parent or trace.name!=expected['name']+'.jsonl' or trace.stat().st_size<=0:
            raise ValueError('physical control trace not bound to its declared case')
        final_failure=None
        try:loaded_opposed_contact(case['final_contact'])
        except (KeyError,TypeError,ValueError) as exc:final_failure=str(exc)
        if case.get('final_loaded_geometry_failure')!=final_failure:
            raise ValueError('physical control final contact differs from independent loaded geometry')
        if expected['expected_loaded']:
            first=case.get('first_loaded_contact')
            if (case.get('final_loaded_observed') is not True or final_failure is not None
                    or not isinstance(first,dict) or not positive_int(first.get('local_step'))
                    or first['local_step']>1000 or first.get('diagnostic_step')!=first['local_step']
                    or first.get('independent_loaded_geometry_failure') is not None):
                raise ValueError('positive physical control lacks actual first/final loaded contact')
            loaded_opposed_contact(first['contact'])
        elif (case.get('first_loaded_contact') is not None or case.get('final_loaded_observed') is not False
                or case.get('negative_control_rejected_loaded') is not True
                or not isinstance(final_failure,str) or not final_failure):
            raise ValueError('negative physical control unexpectedly loaded or lacks independent rejection')
    checked_path(document['withheld_derived_xml']);checked_path(document['source_model'])
    return dict(cases=4,physical_steps=4000,positive_original_prefix_steps=131,
        diagnostic_sealing=diagnostic_sealing,controls_sealing=controls_sealing,
        original_plan=study['original_diagnostic_plan'],scope='physical component controls only; not full task or calibration')


def retained_project_source(source,manifest,frozen):
    path=source['path'];expected=source['sha256']
    if expected!=source.get('expected_sha256') or frozen.get(path)!=expected:
        raise ValueError('historical imported project source differs from its own manifest')
    actual=reference(path)
    if actual['sha256']==expected:return dict(original_path=path,source_manifest=manifest,verified=actual,archived=False)
    newly_archived=retained_newly_changed_source(source=source,manifest_ref=manifest,frozen=frozen,
        campaign=C,reference=reference,checked_path=checked_path)
    if newly_archived is not None:return newly_archived
    finger_allowed={str(W/'simulation_validation'/n) for n in ('a_physics_run.py','a_physics_worker.py','production_sensor_graph.py','graph_process.py')}
    endpoint_allowed={str(W/'simulation_validation'/n) for n in ('a_physics_run.py','a_physics_worker.py','production_sensor_graph.py')}
    if manifest==reference(FINGER_SOURCE) and path in finger_allowed:
        archive=C/'endpoint_exit_plan_r1280/before'/Path(path).name
    elif manifest==reference(ENDPOINT_SOURCE) and path in endpoint_allowed:
        archive=C/'completion_source_poll_plan_r1340/before'/Path(path).name
    else:raise ValueError('historical source changed without an exact authorized archive: '+path)
    archived=reference(archive)
    if archived['sha256']!=expected:raise ValueError('archived historical source differs from manifest/import audit')
    return dict(original_path=path,source_manifest=manifest,verified=archived,archived=True,current_source=actual)


def verify_policy_check_cases(summary,manifest):
    """Verify individual JUnit passes while preserving original group5 rc1."""
    import xml.etree.ElementTree as ET
    old_root=C/'finger_policy_checks_r1264';new_root=FINGER_CHECKS.parent
    cache={}
    def raw(ref):
        key=(ref['path'],ref['sha256'])
        if key not in cache:cache[key]=checked_path(ref).read_bytes()
        return cache[key]
    def document(ref):return json.loads(raw(ref))
    old_ref=reference(old_root/'results.json');old=document(old_ref)
    old_criteria_ref=reference(old_root/'criteria.json');old_criteria=document(old_criteria_ref)
    criterion=document(summary['criteria'])
    nodeids=document(old_criteria['collected_nodeids']);mapping=document(old_criteria['collected_junit_ids'])
    node='simulation_validation/test_task_clock.py::test_actual_perception_child_shares_origin_and_never_advances_time_by_waiting'
    if (old.get('all_passed') is not False or old.get('source_manifest')!=manifest
            or old.get('plan')!=reference(FINGER_PLAN) or old_criteria.get('source_manifest')!=manifest
            or old_criteria.get('plan')!=reference(FINGER_PLAN) or old.get('expected_total_cases')!=438
            or old.get('total_cases')!=438 or old.get('exact_collected_test_coverage') is not True
            or len(nodeids)!=438 or len(set(nodeids))!=438 or set(mapping)!=set(nodeids)
            or len(set(mapping.values()))!=438 or node not in mapping
            or summary.get('original_failed_results')!=old_ref or summary.get('original_suite_all_passed') is not False
            or summary.get('runtime_and_test_source_unchanged') is not True
            or summary.get('rerun_cases')!=1 or summary.get('reused_original_positive_cases')!=437
            or summary.get('reused_original_group5_positive_cases')!=139
            or criterion.get('previous_results')!=old_ref or criterion.get('previous_criteria')!=old_criteria_ref
            or criterion.get('rerun_nodeids')!=[node] or criterion.get('rerun_cases')!=1
            or criterion.get('collection_nodeids')!=old_criteria['collected_nodeids']
            or criterion.get('collection_junit_ids')!=old_criteria['collected_junit_ids']
            or criterion.get('source_manifest')!=manifest or criterion.get('plan')!=reference(FINGER_PLAN)):
        raise ValueError('original failed suite/438 collection/single-case repair source identities differ')
    groups=old_criteria['groups']
    if len(groups)!=8 or collections.Counter(n for g in groups for n in g)!=collections.Counter(nodeids):
        raise ValueError('original exact8group collection mapping differs')
    group_by_id={n:i for i,g in enumerate(groups) for n in g}
    frozen=json.loads(checked_path(manifest).read_bytes())['canonical_source_sha256']
    historical_projects={}
    safety_cache={};junit_cache={}
    def safety(record,directory,rc):
        expected=reference(directory/'isolation_result.json')
        if record.get('isolation')!=expected:raise ValueError('case isolation ref escapes actual group')
        key=(expected['path'],expected['sha256'])
        if key not in safety_cache:
            iso=document(expected)
            if (iso.get('schema')!=1 or iso.get('source_manifest_sha256')!=manifest['sha256']
                    or iso.get('returncode')!=rc or iso.get('passed') is not (rc==0)
                    or iso.get('source_changed')!=[] or iso.get('import_violations')!=[] or iso.get('boundary_attempts')!=[]):
                raise ValueError('case original source/isolation outcome changed')
            sandbox=iso['sandbox'];seccomp=iso['seccomp']
            if (sandbox.get('private_namespace_verified') is not True
                    or sandbox.get('net_namespace')==sandbox.get('host_net_namespace')
                    or sandbox.get('allow_own_loopback') is not False
                    or seccomp.get('installed') is not True or seccomp.get('no_new_privs') is not True
                    or seccomp.get('network_syscalls_permitted') is not False):
                raise ValueError('actual case kernel boundary not verified')
            seccomp_ref=reference(directory/'seccomp.json');sandbox_ref=reference(directory/'sandbox.jsonl')
            if document(seccomp_ref)!=seccomp or json.loads(raw(sandbox_ref).splitlines()[0])!=sandbox:
                raise ValueError('actual kernel boundary record differs')
            boundary=directory/'boundary.jsonl'
            if boundary.exists() and boundary.read_bytes().strip():raise ValueError('actual boundary attempts recorded')
            imports=[reference(p) for p in sorted(directory.glob('imports.*.json'))]
            events=[reference(p) for p in sorted(directory.glob('source_events.*.jsonl'))]
            if not imports or len(imports)!=iso['imported_source_audits'] or not events:
                raise ValueError('case source/import audit coverage missing')
            for ref in imports:
                item=document(ref)
                if item.get('schema')!=1 or item.get('complete') is not True or item.get('violations')!=[] or not item.get('sources'):
                    raise ValueError('actual imported-source audit incomplete')
                for source in item['sources']:
                    if source['sha256']!=source['expected_sha256']:
                        raise ValueError('actual imported source digest mismatch')
                    if source.get('category')=='project' and source['path'] not in historical_projects:
                        historical_projects[source['path']]=retained_project_source(source,manifest,frozen)
            for ref in events:
                for line in raw(ref).splitlines():
                    item=json.loads(line)
                    if item['sha256']!=item['expected_sha256']:raise ValueError('source event mismatch')
                    if item.get('category')=='project' and item['path'] not in historical_projects:
                        historical_projects[item['path']]=retained_project_source(item,manifest,frozen)
            safety_cache[key]=dict(imported_source_audits=imports,source_events=events,
                seccomp=seccomp_ref,sandbox=sandbox_ref)
        if (record.get('safety_verified') is not True or record.get('original_suite_pytest_returncode')!=rc
                or record.get('original_isolation_passed') is not (rc==0)
                or any(record.get(k)!=v for k,v in safety_cache[key].items())):
            raise ValueError('case safety/original outcome metadata differs')
    def cases(ref):
        key=(ref['path'],ref['sha256'])
        if key not in junit_cache:
            parsed=list(ET.fromstring(raw(ref)).iter('testcase'))
            ids=[x.get('classname','')+'::'+x.get('name','') for x in parsed]
            if not parsed or len(ids)!=len(set(ids)):raise ValueError('actual JUnit absent/duplicate identities')
            junit_cache[key]={name:[x for x in case if x.tag in ('failure','error','skipped')]
                for name,case in zip(ids,parsed)}
        return junit_cache[key]
    safety(summary['collection_audit'],old_root/'collection',0)
    old_junits={}
    for i in range(8):
        ref=reference(old_root/('group_%d'%i)/'junit.xml');observed=cases(ref)
        if set(observed)!={mapping[n] for n in groups[i]} or old['rows'][i]['junit']!=ref:
            raise ValueError('original group JUnit/collection changed')
        old_junits[i]=ref
        bad={identity:errors for identity,errors in observed.items() if errors}
        expected_bad={mapping[node]} if i==5 else set()
        if set(bad)!=expected_bad:raise ValueError('original failure distribution changed')
        if i==5:
            errors=bad[mapping[node]]
            if (len(errors)!=1 or errors[0].tag!='failure'
                    or errors[0].get('message')!="KeyError: 'SIMULATION_CLOCK_PARAMETERS'"):
                raise ValueError('original excluded fixture failure differs')
    accepted=summary.get('case_results')
    if (not isinstance(accepted,list) or len(accepted)!=438
            or [x.get('nodeid') for x in accepted]!=nodeids
            or len({x.get('nodeid') for x in accepted})!=438
            or collections.Counter(x.get('junit_test_id') for x in accepted)!=collections.Counter(mapping.values())):
        raise ValueError('accepted individual test coverage differs/duplicates/missing')
    origins=collections.Counter()
    for record in accepted:
        n=record['nodeid'];g=group_by_id[n];fresh=n==node;origin='R1264b_single_fixture_rerun' if fresh else 'R1264_original_positive_case'
        directory=new_root/'fixture' if fresh else old_root/('group_%d'%g)
        ref=reference(directory/'junit.xml')
        if (record.get('passed') is not True or type(record.get('group')) is not int or record['group']!=g
                or record.get('junit_test_id')!=mapping[n] or record.get('evidence_origin')!=origin
                or record.get('junit')!=ref or mapping[n] not in cases(ref) or cases(ref)[mapping[n]]):
            raise ValueError('accepted individual test lacks actual original JUnit pass: '+n)
        if fresh and set(cases(ref))!={mapping[n]}:raise ValueError('fresh repair ran more than the single fixture')
        safety(record,directory,0 if fresh or g!=5 else 1)
        origins[origin]+=1
    if origins!={'R1264_original_positive_case':437,'R1264b_single_fixture_rerun':1}:
        raise ValueError('exact437old+1new composition differs')
    excluded=summary['excluded_original_failure']
    if (excluded.get('nodeid')!=node or excluded.get('junit_test_id')!=mapping[node]
            or excluded.get('junit')!=old_junits[5]
            or excluded.get('isolation')!=reference(old_root/'group_5/isolation_result.json')
            or excluded.get('original_outcome')!='failed'
            or excluded.get('failure_message')!="KeyError: 'SIMULATION_CLOCK_PARAMETERS'"):
        raise ValueError('original failed case was erased or relabelled')
    fresh=next(x for x in accepted if x['nodeid']==node)
    child_path=Path(fresh['actual_perception_child']['path'])
    child_path.relative_to(new_root/'fixture/testdata')
    if Path(fresh['actual_child_clock']['path'])!=child_path.parent/'task_clock/results.json':
        raise ValueError('fresh actual child clock leaves the real test output')
    child=document(fresh['actual_perception_child']);clock=document(fresh['actual_child_clock'])
    epoch=1_794_407_527_643_577_084
    if (child.get('physical_steps')!=0 or child.get('failure') or child.get('background_failures')
            or child.get('last_source_ns')!=epoch+12_000_000
            or clock.get('binding')!=dict(source_epoch_ns=epoch,monotonic_origin_ns=20_000_000_000)
            or clock.get('simulated_elapsed_sec')!=.012 or not clock.get('real_elapsed_sec',0.)>.03
            or clock.get('global_host_clock_replaced') is not False
            or summary.get('actual_perception_child')!=fresh['actual_perception_child']
            or summary.get('actual_child_clock')!=fresh['actual_child_clock']):
        raise ValueError('actual repaired child clock evidence incomplete')
    if summary.get('parameters')!=reference(C/'simulation_speed_parameters_r1192/derived_parameters.json'):
        raise ValueError('fixture did not bind actual immutable speed parameters')
    return dict(cases=438,reused_positive_cases=437,rerun_positive_cases=1,
        historical_project_source_proofs=historical_projects,
        original_suite_all_passed=False,original_failed_results=old_ref,
        changed_sources=old['changed_sources'],added_sources=old['added_sources'],
        original_failed_case_preserved=True,actual_child_physical_steps=0)


def verify_finger_trace_sealing(study_root,source_manifest,baseline_name):
    """Audit new closed-file binding without rewriting the old prefix reference."""
    receipt_ref=reference(study_root/'sealing_receipt.json')
    receipt=json.loads(checked_path(receipt_ref).read_bytes())
    result_ref=reference(study_root/'results.json');original=json.loads(checked_path(result_ref).read_bytes())
    iso_ref=reference(study_root/'isolation_result.json');iso=json.loads(checked_path(iso_ref).read_bytes())
    criteria_ref=original['criteria'];criteria=json.loads(checked_path(criteria_ref).read_bytes())
    if (receipt.get('schema')!=1 or receipt.get('kind')!='closed_finger_trace_sealing_v1'
            or receipt.get('original_results')!=result_ref or receipt.get('isolation')!=iso_ref
            or receipt.get('source_manifest')!=reference(source_manifest) or receipt.get('criteria')!=criteria_ref
            or receipt.get('evidence_binding_only') is not True or receipt.get('all_cases_passed') is not True
            or receipt.get('physical_trial_repeated') is not False or receipt.get('new_mj_step_calls')!=0
            or receipt.get('original_results_modified') is not False or receipt.get('original_traces_modified') is not False
            or receipt.get('qualification_passed') is not None or receipt.get('simulation_phase_success') is not None
            or receipt.get('full_task_success') is not None or receipt.get('lift_tested') is not False
            or receipt.get('source_trajectory_reread') is not False
            or iso.get('passed') is not True or iso.get('returncode')!=0
            or iso.get('source_manifest_sha256')!=reference(source_manifest)['sha256']
            or iso.get('source_changed') or iso.get('import_violations') or iso.get('boundary_attempts')):
        raise ValueError('closed trace receipt source/original immutable results/isolation/scope differs')
    if receipt.get('verifier')!=reference(W/'.runtime/simulation_resume_r1017/seal_finger_traces_r1268.py'):
        raise ValueError('receipt verifier source differs')
    checked_path(receipt['verifier'])
    if receipt.get('command')!=reference(study_root/'command.json'):
        raise ValueError('sealing receipt original isolated command reference differs')
    command=json.loads(checked_path(receipt['command']).read_bytes())
    if command.get('manifest_sha256')!=reference(source_manifest)['sha256']:
        raise ValueError('sealing receipt original command/source binding differs')
    expected_imports=[reference(p) for p in sorted(study_root.glob('imports.*.json'))]
    if not expected_imports or receipt.get('import_audits')!=expected_imports or len(expected_imports)!=iso.get('imported_source_audits'):
        raise ValueError('sealing receipt original import audit coverage differs')
    historical_manifest=reference(source_manifest)
    historical_frozen=json.loads(checked_path(historical_manifest).read_bytes())['canonical_source_sha256']
    verified_historical_sources={}
    for ref in expected_imports:
        imported=json.loads(checked_path(ref).read_bytes())
        if imported.get('complete') is not True or imported.get('violations'):
            raise ValueError('original physical study import audit incomplete')
        for source in imported.get('sources',[]):
            if source['sha256']!=source['expected_sha256']:
                raise ValueError('physical study historical imported source digest mismatch')
            if source.get('category')=='project' and source['path'] not in verified_historical_sources:
                verified_historical_sources[source['path']]=retained_project_source(source,historical_manifest,historical_frozen)
    # Both studies reuse the same original132sample window. Only A/P may claim131matches.
    diagnostic_criteria=(criteria if original.get('kind')!='finite_closure_policy_controls' else
        json.loads(checked_path(criteria['original_diagnostic_plan']).read_bytes()))
    if receipt.get('recorded_window')!=diagnostic_criteria['recorded_window']:
        raise ValueError('sealing receipt original bounded window reference differs')
    source_window=[json.loads(s) for s in checked_path(diagnostic_criteria['recorded_window']).read_bytes().splitlines() if s]
    checkpoint=json.loads(checked_path(diagnostic_criteria['checkpoint']).read_bytes())
    scene=json.loads(checked_path(diagnostic_criteria['scene_manifest']).read_bytes())
    nq=scene['nq'];nv=scene['nv'];nu=scene['nu'];dt=diagnostic_criteria['physics_timestep_sec']
    if (len(source_window)!=132 or source_window[0]!=checkpoint
            or scene.get('state_spec')!=8191 or diagnostic_criteria.get('state_spec')!=8191
            or nq!=15 or nv!=14 or nu!=8 or dt!=.002
            or [r['real_mj_step_calls'] for r in source_window]!=list(range(107310,107442))):
        raise ValueError('original state layout/132sample source window differs')
    cases=original['cases'];witnesses=receipt.get('cases')
    if (not isinstance(witnesses,list) or len(witnesses)!=len(cases)
            or [x.get('name') for x in witnesses]!=[x['name'] for x in cases]
            or baseline_name not in {x['name'] for x in cases}):
        raise ValueError('sealing receipt case set/order differs')
    from simulation_validation.closure_phase import loaded_opposed_contact
    closed_by_name={}
    def contact_failure(contact):
        try:loaded_opposed_contact(contact);return None
        except (KeyError,TypeError,ValueError) as exc:return str(exc)
    def subset_snapshot(snapshot,row):
        return (isinstance(snapshot,dict) and set(snapshot)<=set(row)
            and all(json.dumps(snapshot[k],sort_keys=True,allow_nan=False)==json.dumps(row[k],sort_keys=True,allow_nan=False)
                for k in snapshot))
    for case,witness in zip(cases,witnesses):
        old=case['trace'];closed_ref=witness['closed_trace']
        if (witness.get('original_trace')!=old or closed_ref['path']!=old['path']
                or Path(old['path']).parent!=study_root or Path(old['path']).name!=case['name']+'.jsonl'
                or witness.get('original_digest_matches_closed_prefix') is not True
                or witness.get('prefix_search_tail_limit_bytes')!=65536
                or witness.get('prefix_match_count')!=1):
            raise ValueError('closed trace must preserve and explicitly prove the original prefix ref')
        closed=checked_path(closed_ref);size=closed.stat().st_size
        if (type(witness.get('closed_bytes')) is not int or witness['closed_bytes']!=size
                or type(witness.get('original_prefix_bytes')) is not int
                or not max(0,size-65536)<=witness['original_prefix_bytes']<=size
                or witness.get('unflushed_tail_bytes')!=size-witness['original_prefix_bytes']):
            raise ValueError('declared bounded old-prefix/closed-file byte counts differ')
        tail_start=max(0,size-65536);prefix=hashlib.sha256();matches=[];prefix_lines=0
        with closed.open('rb') as stream:
            remaining=tail_start
            while remaining:
                block=stream.read(min(65536,remaining))
                if not block:raise ValueError('closed prefix truncated during audit')
                prefix.update(block);prefix_lines+=block.count(b'\n');remaining-=len(block)
            tail=stream.read()
        for i in range(len(tail)+1):
            if prefix.hexdigest()==old['sha256']:matches.append(tail_start+i)
            if i<len(tail):prefix.update(tail[i:i+1])
        complete_digest=closed_ref['sha256']==old['sha256']
        if (witness.get('original_digest_matches_complete_closed_file') is not complete_digest
                or witness.get('original_complete_file_reference_valid') is not complete_digest
                or witness.get('original_prefix_complete_lines')!=prefix_lines+tail[:witness['original_prefix_bytes']-tail_start].count(b'\n')):
            raise ValueError('original prefix-only reference was relabelled as complete')
        if matches!=[witness['original_prefix_bytes']]:
            raise ValueError('old SHA is not the unique declared closed-file prefix within bounded64KiB')
        count=0;peak=0.;first_error=None;first_loaded=None;first_any=None;last=None;baseline=0
        previous=checkpoint['simulation_time_sec']
        with closed.open('rb') as stream:
            for line in stream:
                if not line.strip():raise ValueError('blank/unaccounted physical control trace row')
                row=json.loads(line);count+=1;sim=row['simulation_time_sec']
                if (type(row.get('local_step')) is not int or row['local_step']!=count
                        or type(sim) not in (int,float) or not math.isfinite(sim)
                        or not math.isclose(sim-previous,dt,rel_tol=1e-9,abs_tol=1e-8)
                        or not math.isclose(row['source_elapsed_from_checkpoint_sec'],sim-checkpoint['simulation_time_sec'],rel_tol=1e-9,abs_tol=1e-8)
                        or any(not isinstance(row.get(k),list) or len(row[k])!=n for k,n in (('qpos',nq),('qvel',nv),('ctrl',nu)))
                        or any(type(v) not in (int,float) or not math.isfinite(v) for k in ('qpos','qvel','ctrl') for v in row[k])):
                    raise ValueError('closed trace lacks1000contiguous finite actual local/time/control rows')
                if 'diagnostic_step' in row and row['diagnostic_step']!=count:
                    raise ValueError('control diagnostic step changed')
                if 'source_equivalent_step' in row and row['source_equivalent_step']!=107310+count:
                    raise ValueError('diagnostic source-equivalent step changed')
                error=max(abs(row['qpos'][i]-row['ctrl'][i]) for i in (6,7))
                if row['finger_error_m']!=error:raise ValueError('closed raw error differs from physical qpos/ctrl')
                peak=max(peak,error)
                if error>.001 and first_error is None:first_error=row
                loaded_failure=contact_failure(row['contact'])
                if row.get('independent_loaded_geometry_failure')!=loaded_failure:
                    raise ValueError('raw loaded-geometry annotation differs')
                if loaded_failure is None and first_loaded is None:first_loaded=row
                classification=row['contact']['classification']
                if first_any is None and (classification['left_contact'] or classification['right_contact']):first_any=row
                if case['name']==baseline_name and count<=131:
                    expected=source_window[count];state=expected['state']
                    if (len(state)!=scene['state_size'] or state[0]!=expected['simulation_time_sec']
                            or sim!=expected['simulation_time_sec']
                            or state[1:9]!=expected['measurement']['joint_qpos']
                            or state[1+nq:1+nq+8]!=expected['measurement']['joint_qvel']
                            or state[1+nq+2*nv:1+nq+2*nv+nu]!=expected['measurement']['ctrl']
                            or row['ctrl']!=expected['measurement']['ctrl']
                            or max(abs(a-b) for a,b in zip(row['qpos'],state[1:1+nq]))>diagnostic_criteria['baseline_match_qpos_atol']
                            or max(abs(a-b) for a,b in zip(row['qvel'],state[1+nq:1+nq+nv]))>diagnostic_criteria['baseline_match_qvel_atol']):
                        raise ValueError('original131sample full qpos/qvel/ctrl/time prefix changed')
                    baseline+=1
                previous=sim;last=row
        if (count!=1000 or type(witness.get('actual_rows')) is not int or witness['actual_rows']!=count
                or case.get('physical_steps')!=count
                or not math.isclose(case['simulated_sec'],last['simulation_time_sec']-checkpoint['simulation_time_sec'],rel_tol=1e-9,abs_tol=1e-8)
                or witness.get('baseline_matched_steps')!=baseline
                or case.get('baseline_matched_steps')!=baseline
                or witness.get('peak_error_m')!=peak or case.get('maximum_finger_error_m')!=peak
                or witness.get('first_1mm_step')!=(first_error['local_step'] if first_error else None)
                or witness.get('first_loaded_step')!=(first_loaded['local_step'] if first_loaded else None)
                or witness.get('final_loaded') is not (contact_failure(last['contact']) is None)
                or witness.get('final_contact_matches_original') is not True
                or last['contact']!=case.get('final_contact')
                or case.get('final_loaded_geometry_failure')!=contact_failure(last['contact'])):
            raise ValueError('closed rows/first-peak-final contact/original result/receipt disagree')
        for key,row in (('first_1mm_crossing',first_error),('first_loaded_contact',first_loaded),('first_any_finger_contact',first_any)):
            recorded=case.get(key)
            if (row is None and recorded is not None) or (row is not None and not subset_snapshot(recorded,row)):
                raise ValueError('closed trace first-event measurement differs from immutable original case: '+key)
        closed_by_name[case['name']]=closed_ref
    return dict(receipt=receipt_ref,closed_traces=closed_by_name,actual_rows_per_case=1000,
        baseline_matched_steps=131,original_prefix_refs_preserved=True,new_mj_step_calls=0,evidence_binding_only=True)


# Integrated into review_r1289_draft.py before main; never standalone executed.
ENDPOINT_PLAN=C/'endpoint_exit_plan_r1280/criteria.json'
ENDPOINT_CHECKS=C/'endpoint_exit_checks_r1282/results.json'
ENDPOINT_FLAG='closure_endpoint_handshake_candidate'
ENDPOINT_STOP='SIMULATION_CLOSURE_ENDPOINT_REQUESTED'
ENDPOINT_MESSAGE='SIMULATION_CLOSURE_ENDPOINT: awaiting independent MuJoCo contact/chain evaluation; no lift'
ENDPOINT_ADDED_NAMES={'closure_endpoint_handoff.py','test_closure_endpoint_handoff.py'}
ENDPOINT_RETAINED_SCHEDULE_TEST_IDS={
    'simulation_validation/test_task_state_schedule.py::test_concurrent_calls_serialize_without_retimestamps',
    'simulation_validation/test_task_state_schedule.py::test_original_gateway_order_and_revocation_checks_remain[duplicate]',
    'simulation_validation/test_task_state_schedule.py::test_original_gateway_order_and_revocation_checks_remain[fresh]',
    'simulation_validation/test_task_state_schedule.py::test_original_gateway_order_and_revocation_checks_remain[future]',
    'simulation_validation/test_task_state_schedule.py::test_original_gateway_order_and_revocation_checks_remain[old]',
    'simulation_validation/test_task_state_schedule.py::test_original_gateway_order_and_revocation_checks_remain[terminal]',
    'simulation_validation/test_task_state_schedule.py::test_original_special_budget_stamp_is_preserved',
    'simulation_validation/test_task_state_schedule.py::test_original_state_generation_waits_for_external_source_steps[stages0]',
    'simulation_validation/test_task_state_schedule.py::test_original_state_generation_waits_for_external_source_steps[stages1]',
    'simulation_validation/test_task_state_schedule.py::test_original_state_generation_waits_for_external_source_steps[stages2]',
    'simulation_validation/test_task_state_schedule.py::test_original_state_generation_waits_for_external_source_steps[stages3]',
    'simulation_validation/test_task_state_schedule.py::test_requires_explicit_physical_clock_and_bounded_watchdog',
    'simulation_validation/test_task_state_schedule.py::test_shutdown_interrupts_wait_without_publication',
    'simulation_validation/test_task_state_schedule.py::test_source_step_during_original_call_is_also_respected',
    'simulation_validation/test_task_state_schedule.py::test_stalled_source_does_not_invent_tick_or_publish',
}


def verify_endpoint_checks(summary,manifest,plan_ref):
    if (summary.get('all_passed') is not True or summary.get('source_manifest')!=manifest
            or summary.get('plan')!=plan_ref or summary.get('exact_collected_test_coverage') is not True
            or not positive_int(summary.get('total_cases'))
            or summary.get('expected_total_cases')!=summary['total_cases']):
        raise ValueError('new1281 endpoint checks incomplete')
    criterion=json.loads(checked_path(reference(ENDPOINT_CHECKS.parent/'criteria.json')).read_bytes())
    if criterion.get('source_manifest')!=manifest or criterion.get('plan')!=plan_ref:
        raise ValueError('endpoint checks actual criteria binding differs')
    nodeids=json.loads(checked_path(criterion['collected_nodeids']).read_bytes())
    mapping=json.loads(checked_path(criterion['collected_junit_ids']).read_bytes())
    old=json.loads(checked_path(reference(FINGER_CHECKS)).read_bytes())
    retained={x['nodeid'] for x in old['case_results']}
    if (len(nodeids)!=summary['total_cases'] or len(nodeids)!=len(set(nodeids)) or set(mapping)!=set(nodeids)
            or len(set(mapping.values()))!=len(nodeids) or not retained<set(nodeids)):
        raise ValueError('new collection must retain438 unique IDs plus exact terminal tests')
    allowed={'simulation_validation/'+n for n in ENDPOINT_ADDED_NAMES if n.startswith('test_')}
    additional=set(nodeids)-retained
    schedule=additional & ENDPOINT_RETAINED_SCHEDULE_TEST_IDS
    terminal=additional-schedule
    schedule_path=str(W/'simulation_validation/test_task_state_schedule.py')
    schedule_sha='949271db5f5fcc21c700d4c17957f7cae6e63bbd8e28b373e0ae7358d36f87b8'
    before=json.loads(checked_path(reference(FINGER_SOURCE)).read_bytes())['canonical_source_sha256']
    current=json.loads(checked_path(manifest).read_bytes())['canonical_source_sha256']
    if (schedule!=ENDPOINT_RETAINED_SCHEDULE_TEST_IDS or len(terminal)!=70 or len(nodeids)!=523
            or not allowed or any(x.split('::')[0] not in allowed for x in terminal)
            or before.get(schedule_path)!=schedule_sha or current.get(schedule_path)!=schedule_sha
            or reference(schedule_path)['sha256']!=schedule_sha):
        raise ValueError('exact15unchanged schedule tests plus70declared endpoint tests differ')
    rows=summary.get('rows');actual=[];proof=[]
    if not isinstance(rows,list) or [r.get('group') for r in rows]!=list(range(8)):
        raise ValueError('eight new source-bound endpoint test groups required')
    for row in rows:
        junit_path=checked_path(row['junit']);root=junit_path.parent
        iso_ref=reference(root/'isolation_result.json');iso=json.loads(checked_path(iso_ref).read_bytes())
        audits=[json.loads(p.read_bytes()) for p in root.glob('imports.*.json')]
        if (row.get('passed') is not True or row.get('exact_group_coverage') is not True or row.get('isolation')!=iso
                or iso.get('passed') is not True or iso.get('returncode')!=0
                or iso.get('source_manifest_sha256')!=manifest['sha256'] or iso.get('source_changed')
                or iso.get('import_violations') or iso.get('boundary_attempts') or not audits
                or len(audits)!=iso.get('imported_source_audits')
                or not all(a.get('complete') is True and a.get('violations')==[]
                    and all(s.get('sha256')==s.get('expected_sha256') for s in a.get('sources',[])) for a in audits)
                or iso.get('sandbox',{}).get('private_namespace_verified') is not True
                or iso.get('seccomp',{}).get('installed') is not True
                or iso.get('seccomp',{}).get('network_syscalls_permitted') is not False):
            raise ValueError('new endpoint group execution/isolation audit failed')
        historical_sources=json.loads(checked_path(manifest).read_bytes())['canonical_source_sha256']
        for audit in audits:
            for source in audit.get('sources',[]):
                if source.get('category')=='project':retained_project_source(source,manifest,historical_sources)
        cases=list(__import__('xml.etree.ElementTree',fromlist=['parse']).parse(junit_path).getroot().iter('testcase'))
        ids=[x.get('classname','')+'::'+x.get('name','') for x in cases]
        expected=[mapping[n] for n in criterion['groups'][row['group']]]
        if (not cases or any(any(c.tag in ('failure','error','skipped') for c in x) for x in cases)
                or collections.Counter(ids)!=collections.Counter(expected)
                or collections.Counter(ids)!=collections.Counter(row.get('test_ids',[]))):
            raise ValueError('new endpoint actual JUnit coverage differs')
        actual.extend(ids);proof.append(dict(group=row['group'],junit=row['junit'],isolation=iso_ref,cases=len(ids)))
    if len(actual)!=len(set(actual)) or collections.Counter(actual)!=collections.Counter(mapping.values()):
        raise ValueError('new endpoint total test coverage differs')
    return dict(source_manifest=manifest,total_cases=len(actual),retained_policy_case_ids=438,groups=proof)


def completion_original_derivative():
    original_ref=reference(W/'src/alicia_flexible_grasp_supervisor/scripts/motion_gateway_node.py')
    original_text=checked_path(original_ref).read_text();tree=ast.parse(original_text)
    method=next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name=='_record_completed_controller_reference')
    before=textwrap.dedent(''.join(inspect.getblock(original_text.splitlines(True)[method.lineno-1:])))
    if hashlib.sha256(before.encode()).hexdigest()!='46885b9e223e51eeaeae9a7e08142cdc43f907dcc6040e7a7112c24f106ea652':
        raise ValueError('original completion source/hash differs')
    old_iter='for _ in range(251):';new_iter='for _ in _isolated_completion_polls(self, lease, started, deadline):'
    query='            states = lease.query()\n';guard='            _isolated_completion_check_deadline(self, lease, started, deadline)\n'
    if before.count(old_iter)!=1 or before.count(query)!=1:raise ValueError('exact completion source anchors differ')
    after=before.replace(old_iter,new_iter).replace(query,query+guard)
    rolled=ast.parse(after);loops=[n for n in ast.walk(rolled) if isinstance(n,ast.For) and isinstance(n.iter,ast.Call)
        and isinstance(n.iter.func,ast.Name) and n.iter.func.id=='_isolated_completion_polls']
    if len(loops)!=1:raise ValueError('one completion iterable required')
    loop=loops[0]
    if (ast.dump(loop.body[0],include_attributes=False)!=ast.dump(ast.parse('states = lease.query()').body[0],include_attributes=False)
            or ast.dump(loop.body[1],include_attributes=False)!=ast.dump(ast.parse(guard.strip()).body[0],include_attributes=False)):
        raise ValueError('completion deadline guard placement changed')
    loop.iter=ast.parse('range(251)',mode='eval').body;del loop.body[1]
    normalized=ast.dump(rolled,include_attributes=False)
    if normalized!=ast.dump(ast.parse(before),include_attributes=False):raise ValueError('callback changed outside exact two edits')
    return original_ref,before,after,dict(ast_edits=2,all_other_ast_unchanged=True,original_numeric_deadlines_unchanged=True,
        query_and_states_unchanged=True,real_sleep_unchanged=True,post_loop_quiesce_unchanged=True,
        original_ast_sha256=hashlib.sha256(normalized.encode()).hexdigest())


def verify_completion_checks(summary,manifest,plan_ref):
    criterion_ref=reference(COMPLETION_CHECKS.parent/'criteria.json')
    criterion=json.loads(checked_path(criterion_ref).read_bytes())
    if (summary.get('all_passed') is not True or summary.get('source_manifest')!=manifest
            or summary.get('plan')!=plan_ref or summary.get('exact_collected_test_coverage') is not True
            or summary.get('total_cases')!=548 or summary.get('expected_total_cases')!=548
            or criterion.get('source_manifest')!=manifest or criterion.get('plan')!=plan_ref
            or criterion.get('previous_manifest')!=reference(ENDPOINT_SOURCE)):
        raise ValueError('current548 completion-source checks/source binding incomplete')
    nodeids=json.loads(checked_path(criterion['collected_nodeids']).read_bytes())
    mapping=json.loads(checked_path(criterion['collected_junit_ids']).read_bytes())
    old_criterion=json.loads((ENDPOINT_CHECKS.parent/'criteria.json').read_bytes())
    old_ids=set(json.loads(checked_path(old_criterion['collected_nodeids']).read_bytes()))
    added=set(nodeids)-old_ids
    if (len(nodeids)!=548 or len(set(nodeids))!=548 or set(mapping)!=set(nodeids)
            or len(set(mapping.values()))!=548 or len(old_ids)!=523 or not old_ids<set(nodeids) or len(added)!=25
            or any(n.split('::')[0]!='simulation_validation/test_completion_source_poll.py' for n in added)):
        raise ValueError('exact523 retained plus25 completion tests required')
    if (len(criterion.get('groups',[]))!=8
            or collections.Counter(n for g in criterion['groups'] for n in g)!=collections.Counter(nodeids)):
        raise ValueError('completion exact eight-group collection assignment differs')
    original_ref,before,after,proof=completion_original_derivative()
    generated_sha=hashlib.sha256(after.encode()).hexdigest()
    if generated_sha!='8c8b5d246bc51003c0ceefd8e1deeb61c31213ea967a5c7b3bf1aae7003aff33':
        raise ValueError('generated fixture exact two-edit callback SHA differs')
    rows=summary.get('rows');actual=[];groups=[];verified={};generated={}
    frozen=json.loads(checked_path(manifest).read_bytes())['canonical_source_sha256']
    if not isinstance(rows,list) or [r.get('group') for r in rows]!=list(range(8)):
        raise ValueError('eight source-bound completion test groups required')
    for row in rows:
        junit_path=checked_path(row['junit']);root=junit_path.parent
        iso_ref=reference(root/'isolation_result.json');iso=json.loads(checked_path(iso_ref).read_bytes())
        audits=[json.loads(p.read_bytes()) for p in root.glob('imports.*.json')]
        if (row.get('passed') is not True or row.get('exact_group_coverage') is not True or row.get('isolation')!=iso
                or iso.get('passed') is not True or iso.get('returncode')!=0
                or iso.get('source_manifest_sha256')!=manifest['sha256'] or iso.get('source_changed')
                or iso.get('import_violations') or iso.get('boundary_attempts') or not audits
                or len(audits)!=iso.get('imported_source_audits')
                or iso.get('sandbox',{}).get('private_namespace_verified') is not True
                or iso.get('seccomp',{}).get('installed') is not True
                or iso.get('seccomp',{}).get('network_syscalls_permitted') is not False):
            raise ValueError('completion group execution/isolation failed')
        for audit in audits:
            if audit.get('complete') is not True or audit.get('violations'):raise ValueError('completion import audit incomplete')
            for source in audit.get('sources',[]):
                path=source['path'];category=source.get('category')
                if category=='generated_fixture':
                    p=Path(path);base=root/'testdata'
                    if (row['group']!=0 or source.get('label')!='exec' or source.get('expected_sha256') is not None
                            or p.resolve(strict=True)!=p or not base in p.parents or p.parent.name!='candidate'
                            or p.name!='isolated_record_completed_controller_reference.py'
                            or source.get('sha256')!=generated_sha or reference(p)['sha256']!=generated_sha
                            or p.read_bytes()!=after.encode()):
                        raise ValueError('unbound fixture is not exact source-derived completion callback')
                    generated[path]=dict(source=reference(p),reconstructed_exact_two_edit_sha256=generated_sha,
                        original_callback_source=original_ref,category='generated_fixture',label='exec',expected_sha256=None)
                    continue
                if source.get('sha256')!=source.get('expected_sha256'):
                    raise ValueError('completion imported source SHA differs')
                if category=='project':
                    if frozen.get(path)!=source['sha256']:
                        raise ValueError('historical completion import differs from its own manifest: '+path)
                    if path not in verified:
                        verified[path]=retained_project_source(source,manifest,frozen)
                elif category!='runner_bootstrap':
                    raise ValueError('unexpected completion import source category: '+str(category))
        cases=list(__import__('xml.etree.ElementTree',fromlist=['parse']).parse(junit_path).getroot().iter('testcase'))
        ids=[x.get('classname','')+'::'+x.get('name','') for x in cases]
        expected=[mapping[n] for n in criterion['groups'][row['group']]]
        if (not cases or any(any(c.tag in ('failure','error','skipped') for c in x) for x in cases)
                or collections.Counter(ids)!=collections.Counter(expected)
                or collections.Counter(ids)!=collections.Counter(row.get('test_ids',[]))):
            raise ValueError('completion JUnit coverage differs')
        actual.extend(ids);groups.append(dict(group=row['group'],junit=row['junit'],isolation=iso_ref,cases=len(ids)))
    if (len(actual)!=len(set(actual)) or collections.Counter(actual)!=collections.Counter(mapping.values())
            or len(generated)!=22):raise ValueError('current548 exact total or22 generated callback coverage differs')
    return dict(source_manifest=manifest,plan=plan_ref,total_cases=548,retained_case_ids=523,
        added_case_ids=25,groups=groups,verified_project_sources=list(verified.values()),generated_fixture_proofs=list(generated.values()))


def completion_original_derivation():
    """Reconstruct, rather than import/execute, the two frozen callback edits."""
    original_ref=reference(W/'src/alicia_flexible_grasp_supervisor/scripts/motion_gateway_node.py')
    text=checked_path(original_ref).read_text();tree=ast.parse(text)
    matches=[n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name=='_record_completed_controller_reference']
    if len(matches)!=1:raise ValueError('exact original completion callback required')
    before=textwrap.dedent(''.join(inspect.getblock(text.splitlines(True)[matches[0].lineno-1:])))
    expected='46885b9e223e51eeaeae9a7e08142cdc43f907dcc6040e7a7112c24f106ea652'
    old_iter='for _ in range(251):';new_iter='for _ in _isolated_completion_polls(self, lease, started, deadline):'
    query='            states = lease.query()\n';guard='            _isolated_completion_check_deadline(self, lease, started, deadline)\n'
    if hashlib.sha256(before.encode()).hexdigest()!=expected or before.count(old_iter)!=1 or before.count(query)!=1:
        raise ValueError('original completion callback source SHA/anchors differ')
    after=before.replace(old_iter,new_iter).replace(query,query+guard)
    rolled=ast.parse(after);loops=[n for n in ast.walk(rolled) if isinstance(n,ast.For) and isinstance(n.iter,ast.Call)
        and isinstance(n.iter.func,ast.Name) and n.iter.func.id=='_isolated_completion_polls']
    if len(loops)!=1:raise ValueError('one exact completion source loop required')
    loop=loops[0]
    if (ast.dump(loop.body[0],include_attributes=False)!=ast.dump(ast.parse('states = lease.query()').body[0],include_attributes=False)
            or ast.dump(loop.body[1],include_attributes=False)!=ast.dump(ast.parse(guard.strip()).body[0],include_attributes=False)):
        raise ValueError('post-query deadline guard is not at the declared boundary')
    loop.iter=ast.parse('range(251)',mode='eval').body;del loop.body[1]
    normalized=ast.dump(rolled,include_attributes=False)
    if normalized!=ast.dump(ast.parse(before),include_attributes=False):raise ValueError('completion callback changed beyond two AST edits')
    proof=dict(ast_edits=2,all_other_ast_unchanged=True,original_numeric_deadlines_unchanged=True,
        query_and_states_unchanged=True,real_sleep_unchanged=True,post_loop_quiesce_unchanged=True,
        original_ast_sha256=hashlib.sha256(normalized.encode()).hexdigest())
    return original_ref,before,after,proof


def verify_completion_source_loop(read,actual_config,graph_config,graph,actions,sensor_epoch):
    plan_ref=reference(COMPLETION_PLAN);plan=json.loads(checked_path(plan_ref).read_bytes())
    checks=json.loads(checked_path(reference(COMPLETION_CHECKS)).read_bytes())
    check_proof=verify_completion_checks(checks,reference(COMPLETION_SOURCE),plan_ref)
    if (plan.get('previous_manifest')!=reference(ENDPOINT_SOURCE) or plan.get('default_enabled') is not False
            or plan.get('optional_flag')!='completion_source_poll_candidate'
            or plan.get('original_source_deadline_sec')!=.5 or plan.get('nonrenewed_real_resource_sec')!=30.
            or plan.get('exact_original_callback_ast_edits')!=2 or plan.get('maximum_complete_task_entries')!=3
            or plan.get('maximum_correction_repeat_entries')!=1 or plan.get('automatic_retry') is not False):
        raise ValueError('finite original-deadline completion plan differs')
    for field in ('all_original_per_step_checks_unchanged','all_original_stationary_terminal_pending_quiesce_checks_retained',
            'message_bytes_and_timestamps_unchanged','physical_model_and_speed_unchanged',
            'source_time_not_advanced_by_candidate','production_source_read_only'):
        if plan.get(field) is not True:raise ValueError('completion invariant absent: '+field)
    launch=json.loads((LAUNCH_ROOT/'criteria.json').read_bytes());runtime=json.loads(RUNTIME_PLAN.read_bytes())
    render=json.loads((RENDER/'session.json').read_bytes());command=read('command.json',required=True)
    round_config=read('round_00/configuration_criteria.json',required=True)
    for record in (launch,runtime,render):
        if (record.get('completion_source_poll_candidate') is not True
                or record.get('completion_source_poll_plan')!=plan_ref
                or record.get('completion_source_poll_checks')!=reference(COMPLETION_CHECKS)
                or record.get('retained_endpoint_source_manifest')!=reference(ENDPOINT_SOURCE)
                or record.get('source_manifest')!=reference(MANIFEST)):
            raise ValueError('completion runtime/source/prerequisite activation differs')
    for record in (actual_config,round_config,graph_config,graph.get('status',{})):
        if not isinstance(record,dict) or record.get('completion_source_poll_candidate') is not True:
            raise ValueError('actual owner or original graph completion candidate disabled')
    for argv in (launch.get('argv'),command.get('command')):option_once(argv,'--completion-source-poll-candidate')
    prefix='production_graph/completion_source_poll/'
    cfg=read(prefix+'configuration.json',required=True)
    if not isinstance(cfg,dict):raise ValueError('actual completion instance configuration missing')
    original_ref,before,after,proof=completion_original_derivation()
    adapter_ref=reference(W/'simulation_validation/completion_source_poll.py')
    patch=''.join(difflib.unified_diff(before.splitlines(True),after.splitlines(True),fromfile='original_completion',tofile='isolated_completion'))
    if (read(prefix+'isolated_record_completed_controller_reference.py',json_data=False,required=True)!=after.encode()
            or read(prefix+'completion_source_poll.patch',json_data=False,required=True)!=patch.encode()):
        raise ValueError('actual callback source or exact two-edit patch differs')
    policy='isolated_completion_original_source_deadline_v1'
    frozen=json.loads(MANIFEST.read_bytes())['canonical_source_sha256']
    if (cfg.get('schema')!=1 or cfg.get('policy')!=policy or cfg.get('enabled') is not True or cfg.get('default')!='off'
            or cfg.get('scope')!=dict(qualified_phase=True,virtual_execution=True,task_clock='physics')
            or cfg.get('original_source')!=original_ref
            or cfg.get('original_handler_sha256')!='46885b9e223e51eeaeae9a7e08142cdc43f907dcc6040e7a7112c24f106ea652'
            or cfg.get('candidate_source')!=reference(G/'completion_source_poll/isolated_record_completed_controller_reference.py')
            or cfg.get('adapter_source')!=adapter_ref or cfg.get('patch')!=reference(G/'completion_source_poll/completion_source_poll.patch')
            or cfg.get('proof')!=proof or cfg.get('real_wall_budget_sec')!=30.
            or cfg.get('original_numeric_half_second_limit')!=.5 or cfg.get('states_and_query_unchanged') is not True
            or any(cfg.get(k) is not False for k in ('source_time_advanced','stationary_synthesized','production_class_modified','hardware_connected','lift_tested'))
            or any(frozen.get(x['path'])!=x['sha256'] for x in (original_ref,adapter_ref))):
        raise ValueError('actual instance callback/source/two-edit configuration differs')
    raw=read('production_graph/virtual_execution/physical_reference/events.jsonl',json_data=False,required=True)
    if not isinstance(raw,bytes):raise ValueError('actual original physical-reference events missing')
    native=[json.loads(line) for line in raw.splitlines() if line]
    files=sorted((G/'completion_source_poll').glob('[0-9][0-9][0-9][0-9][0-9][0-9].json'))
    if not files or [p.stem for p in files]!=['%06d'%i for i in range(1,len(files)+1)]:
        raise ValueError('complete actual completion callback sequence required')
    terminal_actions=[a for a in actions if a.get('verified') is True]
    if not terminal_actions:raise ValueError('no verified actual terminal action')
    receipts=[];used_goals=[];skipped_no_lease=[]
    for file in files:
        row=read(str(file.relative_to(P)),required=True)
        if (not isinstance(row,dict) or row.get('schema')!=1 or row.get('policy')!=policy or row.get('callback_invoked') is not True
                or row.get('original_callback_routing_verified') is not True or row.get('outcome')!='original_callback_returned'
                or row.get('real_wall_budget_sec')!=30. or row.get('physical_steps_advanced_by_candidate')!=0
                or row.get('source_timestamps_changed') is not False or row.get('exception_type') is not None
                or type(row.get('real_wall_elapsed_sec')) not in (int,float)
                or not math.isfinite(row['real_wall_elapsed_sec']) or not 0<=row['real_wall_elapsed_sec']<30.):
            raise ValueError('actual callback failed, was not routed, or exhausted its host budget')
        scope=row.get('source_wait')
        if scope is None:
            skipped_no_lease.append(reference(file));continue
        if (not isinstance(scope,dict) or not isinstance(row.get('planner_routes'),list) or not row['planner_routes']
                or any(type(x)is not str or not x for x in row['planner_routes'])):
            raise ValueError('actual physical callback lacks source scope or bound planner route')
        start=scope['original_started'];deadline=scope['original_deadline'];local=scope['original_local_deadline'];outer=scope['original_outer_deadline']
        polls=scope['polls'];brackets=scope['source_clock_brackets']
        if (not all(type(x)in(int,float) and math.isfinite(x) for x in (start,deadline,local,outer))
                or deadline!=min(local,start+.5) or not start<deadline<=outer or not positive_int(polls)
                or scope.get('post_query_checks')!=polls or not isinstance(brackets,list) or len(brackets)!=2*polls+1
                or scope.get('mapping_tolerance_sec')!=1e-6 or scope.get('original_numeric_half_second_limit')!=.5
                or scope.get('original_deadlines_retained') is not True
                or any(scope.get(k) is not False for k in ('state_values_changed','source_time_advanced_by_candidate','lease_query_replaced','post_loop_quiesce_changed'))):
            raise ValueError('original completion source deadline/poll/query evidence differs')
        origin_ns=scope['mapping_origin_ns'];origin_clock=scope['mapping_origin_clock']
        if type(origin_ns)is not int or type(origin_clock)not in(int,float) or not math.isfinite(origin_clock):
            raise ValueError('actual completion clock mapping origin invalid')
        low=high=previous_ns=previous_clock=None
        for bracket in brackets:
            b=bracket['ros_before_ns'];m=bracket['monotonic'];a=bracket['ros_after_ns']
            if (type(b)is not int or type(a)is not int or not sensor_epoch<=b<=a
                    or type(m)not in(int,float) or not math.isfinite(m) or not start<=m<deadline
                    or (previous_ns is not None and (b<previous_ns or m<previous_clock))):
                raise ValueError('late/backwards/nonfinite actual completion bracket')
            lo=(m-origin_clock)-(a-origin_ns)/1e9;hi=(m-origin_clock)-(b-origin_ns)/1e9
            low=lo if low is None else max(low,lo);high=hi if high is None else min(high,hi)
            if low>high+1e-6 or any(type(bracket.get(k))not in(int,float) or not math.isfinite(bracket[k])
                    or not math.isclose(bracket[k],v,rel_tol=0.,abs_tol=1e-12)
                    for k,v in (('offset_low_sec',lo),('offset_high_sec',hi),('intersection_low_sec',low),('intersection_high_sec',high))):
                raise ValueError('actual completion source offset intersection differs')
            previous_ns=a;previous_clock=m
        first=brackets[0];last=brackets[-1]
        if (origin_ns!=first['ros_before_ns'] or origin_clock!=first['monotonic']
                or scope.get('first_source_ns')!=first['ros_before_ns'] or scope.get('last_source_ns')!=last['ros_after_ns']
                or scope.get('first_source_clock')!=first['monotonic'] or scope.get('last_source_clock')!=last['monotonic']
                or not math.isclose(scope['source_elapsed_sec'],last['monotonic']-start,rel_tol=0.,abs_tol=1e-12)
                or not math.isclose(scope['offset_intersection_low_sec'],low,rel_tol=0.,abs_tol=1e-12)
                or not math.isclose(scope['offset_intersection_high_sec'],high,rel_tol=0.,abs_tol=1e-12)):
            raise ValueError('callback actual source endpoint/offset summary differs')
        eligible=[a for a in terminal_actions if a['terminal']['source_ns']<=first['ros_before_ns']]
        if not eligible:raise ValueError('completion callback precedes measured successful terminal')
        action=max(eligible,key=lambda a:a['terminal']['source_ns']);goal=action['goal_id'];used_goals.append(goal)
        # The query returned before this final BEFORE read. Its AFTER bracket
        # may include another physics tick; do not borrow later truth from it.
        rows=[x for x in native if first['ros_before_ns']<=x.get('source_ns',0)<=last['ros_before_ns']]
        queries=[x for x in rows if x.get('event')=='original_reference_service' and x.get('operation')==0
            and x.get('caller')=='/motion_gateway' and x.get('service') in ('/alicia_d/physical_reference','/bessica_d_hw_interface/physical_reference')]
        if len(queries)<2*polls or any(x.get('success')is not True for x in queries):
            raise ValueError('actual original query receipts do not cover completion polls')
        states=[x for x in rows if x.get('event')=='original_reference_state' and x.get('goal_id')==goal
            and x.get('goal_status')==3 and x.get('goal_error')==0 and x.get('pending_complete') is True
            and x.get('stationary') is True and x.get('evidence_valid') is True and x.get('gated') is False]
        expected_owners={'/alicia_d_driver_node','/bessica_d_hw_interface'}
        if not expected_owners<={x.get('owner') for x in states}:
            raise ValueError('no actual original pending+stationary truth on both endpoints inside the source window')
        receipts.append(dict(record=reference(file),goal_id=goal,polls=polls,source_wait_sec=scope['source_elapsed_sec'],
            original_source_deadline=deadline,first_source_ns=first['ros_before_ns'],last_query_upper_source_ns=last['ros_before_ns'],
            last_bracket_after_source_ns=last['ros_after_ns'],original_query_records=len(queries),
            actual_dual_stationary_receipts=len(states),old251_limit_exceeded=polls>251))
    if not receipts or len(set(used_goals))!=len(used_goals) or terminal_actions[-1]['goal_id'] not in used_goals:
        raise ValueError('actual final descent completion source loop was not independently exercised')
    exceeded=any(x['old251_limit_exceeded'] for x in receipts)
    return dict(configuration=reference(G/'completion_source_poll/configuration.json'),plan=plan_ref,checks=reference(COMPLETION_CHECKS),
        check_proof=check_proof,source_transition=finger_source_lineage()['transitions'][3],
        original_callback_source=original_ref,adapter_source=adapter_ref,derived_source=cfg['candidate_source'],
        original_query_and_states_unchanged=True,callback_receipts=receipts,no_lease_callback_records=skipped_no_lease,
        old251_limit_exceeded_in_this_run=exceeded,counterfactual_old_count_limit_reproduced_by_this_run=exceeded,
        counterfactual_status='observed_actual_poll_count_over251' if exceeded else 'not_reproduced_in_this_run',
        original_numeric_deadline_retained=.5,post_query_no_late_true_verified=True,real_time_acceptance=False)


def original_endpoint_status(graph,attempt,done,worker):
    if not all(type(x) is dict for x in (graph,attempt,done,worker)):
        raise ValueError('original graph/attempt/done/worker dictionaries required')
    status=graph.get('status')
    if type(status) is not dict:
        raise ValueError('original graph.status missing or invalid; no top-level fallback')
    if 'task_start_response' in graph or 'original_attempt_returncode' in graph:
        raise ValueError('misplaced top-level graph status aliases')
    response=done.get('original_response')
    aliases=(response,status.get('task_start_response'),graph.get('original_task_result'),
             graph.get('task_entry_response'),worker.get('original_task_result'))
    for item in aliases:
        if (type(item) is not dict or set(item)!={'success','message','plan_id'}
                or item['success'] is not False or item['message']!=ENDPOINT_MESSAGE
                or type(item['plan_id']) is not str or not item['plan_id']):
            raise ValueError('original endpoint False response absent or contradictory')
    if any(item!=response for item in aliases):
        raise ValueError('original graph status/top/entry/worker/done responses disagree')
    required={'schema','returncode','error','execution_inflight','experiment_stopped',
              'full_task_acceptance_inferred','hardware_connected','success','stop_reason','terminal_reason','source'}
    if not required<=set(attempt):
        raise ValueError('original attempt result fields missing')
    if (type(status.get('original_attempt_returncode')) is not int or status['original_attempt_returncode']!=6
            or type(attempt['returncode']) is not int or attempt['returncode']!=6
            or type(attempt['schema']) is not int or attempt['schema']!=1
            or attempt['error'] is not None or attempt['execution_inflight'] is not False
            or attempt['experiment_stopped'] is not False or attempt['full_task_acceptance_inferred'] is not False
            or attempt['hardware_connected'] is not False or attempt['success'] is not None
            or attempt['stop_reason']!='ORIGINAL_ATTEMPT_RETURNED:6'
            or type(attempt['terminal_reason']) is not str or type(attempt['source']) is not dict
            or graph.get('background_failures')!=[]):
        raise ValueError('original attempt incomplete, failed, or relabelled as production success')
    return dict(response=response,status_returncode=6,original_attempt_returncode=6,
        original_attempt_error=None,execution_inflight=False,experiment_stopped=False,
        original_attempt_success=None,full_task_acceptance_inferred=False,
        original_stop_reason=attempt['stop_reason'],retained_original_terminal_diagnostic=attempt['terminal_reason'],
        production_success_claimed=False)


def verify_terminal_handoff(read,worker,graph,parent,child,endpoint,closed_wire,steps,sensor_epoch,window):
    prefix='production_graph/closure_endpoint_handoff/'
    docs={n:read(prefix+n+'.json',required=True) for n in ('configuration','original_finisher_capture','pending',
        'first_owner_observation','actual_inactive_delivery','completed')}
    if not all(isinstance(x,dict) for x in docs.values()):raise ValueError('six original terminal handoff records required')
    config=docs['configuration'];cap=docs['original_finisher_capture'];pending=docs['pending']
    first=docs['first_owner_observation'];ack=docs['actual_inactive_delivery'];done=docs['completed']
    helper_ref=reference(W/'simulation_validation/closure_endpoint_handoff.py')
    if (config.get('source')!=helper_ref or config.get('source_period_ns')!=20_000_000
            or config.get('maximum_extra_actual_steps')!=10 or config.get('real_message_delivery_delay_ns')!=2_000_000
            or any(config.get(k) is not False for k in ('clock_advanced_by_adapter','task_success_changed','lift_tested',
                'world_truth_received','qualified_closure_phase_adapter_changed'))):
        raise ValueError('original finite hold configuration differs')
    endpoint_ref=reference(G/'closure_phase/endpoint_request.json')
    if (pending.get('endpoint')!=endpoint_ref or pending.get('plan_id')!=endpoint.get('plan_id')
            or pending.get('plan_wire')!=endpoint.get('plan_wire') or cap.get('plan_id')!=pending['plan_id']
            or bytes.fromhex(cap['plan_wire_hex'])!=closed_wire
            or cap.get('plan_wire_sha256')!=hashlib.sha256(closed_wire).hexdigest()
            or pending.get('finisher_capture')!=reference(G/'closure_endpoint_handoff/original_finisher_capture.json')
            or any(pending.get(k)!=cap.get(k) for k in ('task_run_id','selection','event_seq','original_start_plan_id'))
            or not cap.get('task_run_id') or not isinstance(cap.get('selection'),dict)
            or type(cap.get('event_seq')) is not int
            or not cap['captured_source_ns']<=pending['request_source_ns']<=pending['armed_source_ns']
            or pending['request_source_ns']!=endpoint['source_stamp_ns']):
        raise ValueError('original finisher/current replanned wire/invocation binding differs')
    response=done.get('original_response')
    original_attempt=read('production_graph/original_attempt/results.json',required=True)
    original_status_proof=original_endpoint_status(graph,original_attempt,done,worker)
    original_attempt_ref=reference(G/'original_attempt/results.json')
    original_runner_ref=reference(W/'src/alicia_grasp_modes/scripts/mode_aware_grasp_runner.py')
    frozen_sources=json.loads(MANIFEST.read_bytes())['canonical_source_sha256']
    if (original_attempt['source']!=original_runner_ref
            or frozen_sources.get(original_runner_ref['path'])!=original_runner_ref['sha256']):
        raise ValueError('original attempt runner source differs from1281')
    if (not isinstance(response,dict) or response.get('success') is not False or response.get('message')!=ENDPOINT_MESSAGE
            or response.get('plan_id')!=pending['original_start_plan_id']
            or graph['status'].get('task_start_response')!=response or worker.get('original_task_result')!=response
            or graph['status'].get('original_attempt_returncode')!=6 or graph.get('background_failures')
            or done.get('original_phase_success_response') is not False or done.get('task_success_changed') is not False
            or done.get('pending')!=pending or done.get('first_owner')!=first
            or done.get('actual_inactive_delivery')!=reference(G/'closure_endpoint_handoff/actual_inactive_delivery.json')
            or ack.get('pending')!=pending or ack.get('clock_advanced_by_adapter') is not False
            or ack.get('new_physical_steps_by_adapter')!=0):
        raise ValueError('original False response or expected independent phase outcome changed')
    n=first['real_steps'];last=done['last_real_steps'];extra=done['extra_actual_steps']
    if (not positive_int(n) or type(last) is not int or last!=steps or type(extra) is not int
            or not 0<=extra<=10 or last-n!=extra or done.get('maximum_actual_steps')!=10
            or done['last_source_ns']-first['source_ns']!=extra*2_000_000
            or first.get('request_source_ns')!=pending['request_source_ns']
            or not pending['request_source_ns']<=first['source_ns']):
        raise ValueError('terminal source/actual owner step drain exceeds original20ms period')
    held=pending.get('held_control')
    if not isinstance(held,list) or len(held)!=8 or any(type(v) not in (int,float) or not math.isfinite(v) for v in held):
        raise ValueError('finite original eight-axis held control required')
    if [r['real_mj_step_calls'] for r in window]!=list(range(n,last+1)):
        raise ValueError('complete anchor and bounded physical hold rows required')
    for row in window:
        ctrl=row.get('measurement',{}).get('ctrl')
        if (row.get('run_id')!=worker['run_id'] or row.get('phase') not in ('COMPLIANT_CLOSE','HOLDING')
                or not isinstance(ctrl,list) or len(ctrl)!=8 or struct.pack('<8d',*ctrl)!=struct.pack('<8d',*held)):
            raise ValueError('actual terminal hold changed control or physical phase')
    if (sensor_epoch+round(window[0]['simulation_time_sec']*1e9)!=first['source_ns']
            or sensor_epoch+round(window[-1]['simulation_time_sec']*1e9)!=done['last_source_ns']):
        raise ValueError('hold source stamps differ from measured physical clock')
    from alicia_flexible_grasp_supervisor.msg import GraspState
    from std_msgs.msg import String
    classes={'state':GraspState,'event':String};publications=[]
    decoder_sources={k:reference(inspect.getsourcefile(v)) for k,v in classes.items()}
    canonical=json.loads(MANIFEST.read_bytes())['canonical_source_sha256']
    if canonical.get(decoder_sources['state']['path'])!=decoder_sources['state']['sha256']:
        raise ValueError('original project terminal state decoder differs from1281')
    for kind in ('state','event'):
        observed=ack[kind];raw=bytes.fromhex(observed['wire_hex']);msg=classes[kind]();msg.deserialize(raw)
        if message_bytes(msg)!=raw or hashlib.sha256(raw).hexdigest()!=observed['wire_sha256']:
            raise ValueError('terminal original wire failed generated decoder/SHA roundtrip')
        payload=(dict(stamp_ns=msg.header.stamp.to_nsec(),stage=int(msg.stage),state=msg.state,
            active=bool(msg.active),success=bool(msg.success),message=msg.message) if kind=='state' else json.loads(msg.data))
        if (observed.get('kind')!=kind or observed.get('callerid')!='/mode_aware_grasp_task' or payload!=observed['payload']
                or type(payload.get('stage')) is not int or payload['stage']!=10 or payload.get('state')!='HOLDING'
                or payload.get('active') is not False or payload.get('success') is not False
                or payload.get('message')!='execution slot released: '+ENDPOINT_MESSAGE
                or payload.get('stamp_ns')!=observed.get('source_stamp_ns')
                or not pending['request_source_ns']<=observed['source_stamp_ns']
                or not observed['source_stamp_ns']+2_000_000<=observed['delivered_source_ns']<=ack['acknowledged_source_ns']<=done['last_source_ns']):
            raise ValueError('terminal inactive message source/authentication/delivery differs')
        if kind=='event' and (payload.get('kind')!='grasp_task_event_v1' or payload.get('schema_version')!=1
                or payload.get('authority')!='diagnostic_only' or payload.get('execution_authorized') is not False
                or payload.get('task_run_id')!=pending['task_run_id'] or payload.get('selection')!=pending['selection']
                or type(payload.get('event_seq')) is not int or payload['event_seq']<=pending['event_seq']):
            raise ValueError('terminal original diagnostic task invocation/cursor differs')
        topic='/grasp/state' if kind=='state' else '/grasp/task_event'
        matches=[(i,p) for i,p in enumerate(graph.get('publications',[])) if p.get('topic')==topic
            and p.get('publisher')=='/mode_aware_grasp_task' and p.get('payload_sha256')==observed['wire_sha256']
            and p.get('payload_bytes')==len(raw) and p.get('bytes') in (None,observed['wire_hex'])]
        if not matches:raise ValueError('original terminal wire absent from retained actual publication ring')
        for i,p in matches:
            if (p.get('payload_sha256')!=observed['wire_sha256'] or p.get('payload_bytes')!=len(raw)
                    or not observed['source_stamp_ns']<=p['delivery_ns']<=observed['delivered_source_ns']):
                raise ValueError('terminal actual publication/delayed reception evidence differs')
        publications.append(dict(kind=kind,publication_indexes=[i for i,p in matches],wire_sha256=observed['wire_sha256']))
    if any(ack['state']['payload'][k]!=ack['event']['payload'][k] for k in ('stamp_ns','stage','state','active','success','message')):
        raise ValueError('terminal inactive state and task event disagree')
    stop=child.get('expected_stop');error=stop.get('error') if isinstance(stop,dict) else None
    if (not isinstance(stop,dict) or stop.get('kind')!='authenticated_closure_endpoint_control_stop'
            or stop.get('operation')!='next_command' or type(stop.get('request_index')) is not int
            or stop.get('endpoint')!=endpoint_ref or stop.get('terminal_handoff')!=reference(G/'closure_endpoint_handoff/completed.json')
            or stop.get('source_ns')!=done['last_source_ns'] or stop.get('real_steps')!=steps
            or stop.get('original_traceback_preserved') is not True or stop.get('task_success_changed') is not False
            or not isinstance(error,dict) or error.get('type')!='UnavailableBoundary' or error.get('message')!=ENDPOINT_STOP
            or not isinstance(error.get('traceback'),str) or 'closure_endpoint_handoff.py' not in error['traceback']
            or 'UnavailableBoundary: '+ENDPOINT_STOP not in error['traceback']
            or child.get('failure') is not None or parent.get('failure') is not None
            or worker.get('production_graph_failure') is not None):
        raise ValueError('child original expected stop/traceback or fatal failure classification differs')
    if reference(W/'simulation_validation/closure_phase_adapter.py')['sha256']!='452323302a98dfd382dca16d36e4502c24ba34bae24593a0ca463a1e2f5b1f3a':
        raise ValueError('original43-source-qualified closure phase adapter changed')
    return dict(records={n:reference(G/'closure_endpoint_handoff'/(n+'.json')) for n in docs},
        original_false_response_preserved=response,expected_stop=stop,physical_anchor_step=n,
        extra_actual_steps=extra,maximum_actual_steps=10,held_physical_rows=len(window),publications=publications,
        original_generated_decoder_sources=decoder_sources,
        original_graph_status_response_proof=original_status_proof,
        original_attempt_result=original_attempt_ref,original_attempt_runner_source=original_runner_ref,
        task_success_changed=False,full_task_success=None,lift_tested=False)



def production_source_transition(*, campaign, workspace, current_manifest,
                                 reference, checked_path, source_delta):
    """Verify only the declared source1341 -> source1387 transition."""
    before_path = campaign/'source_manifest_r1341.json'
    plan_path = LOADER_PLAN
    plan_ref = reference(plan_path)
    plan = json.loads(checked_path(plan_ref).read_bytes())
    before_ref = reference(before_path)
    current_ref = reference(current_manifest)
    if plan.get('previous_manifest') != before_ref or plan.get('source_manifest') != current_ref:
        raise ValueError('production loader source predecessor differs')
    changed = set(plan.get('changed_sources', []))
    added = set(plan.get('added_sources', []))
    expected_changed = {str(workspace/'simulation_validation'/name) for name in
                        ('production_sensor_graph.py', 'a_twin_evaluator.py')}
    if changed != expected_changed or not added or changed & added:
        raise ValueError('production loader exact changed/addition contract differs')
    loader = str(workspace/'simulation_validation/production_candidate_loader.py')
    if loader not in added:
        raise ValueError('production loader implementation missing from additions')
    archive = revision_archive_sources(current_manifest, reference=reference, checked_path=checked_path)
    transition = source_delta(before_path, current_manifest, changed=changed, added=added, archived=archive)
    old = json.loads(checked_path(before_ref).read_bytes())['canonical_source_sha256']
    new = json.loads(checked_path(current_ref).read_bytes())['canonical_source_sha256']
    archived = {}
    for path in changed:
        ref = reference(LOADER_PLAN.parent/'before'/Path(path).name)
        if ref['sha256'] != old[path]:
            raise ValueError('production loader original source archive differs: '+path)
        archived[path] = ref
    proposals = plan.get('proposed_files')
    extra = plan.get('additional_declared_sources')
    direct_added = {str(workspace/'simulation_validation'/name) for name in
        ('production_candidate_loader.py','test_production_candidate_loader.py')}
    direct = changed | direct_added
    if (not isinstance(proposals,list) or len(proposals)!=len(direct)
            or {x.get('target') for x in proposals}!=direct or not isinstance(extra,dict)
            or set(extra)!=(added-direct_added) or set(extra)&direct
            or set(extra)|direct!=changed|added
            or any(new.get(path)!=sha for path,sha in extra.items())):
        raise ValueError('production loader exact proposal/additional-source inventories differ')
    for item in proposals:
        path = item['target']
        if (item.get('previous_sha256') != old.get(path)
                or reference(checked_path(item['proposal']))['sha256'] != new.get(path)):
            raise ValueError('production loader proposal/source identity differs: '+path)
    return dict(transition=transition, source_plan=plan_ref, before_archives=archived,
                additional_declared_sources=extra,
                production_source_files_modified=False,
                active_candidate_record=json.loads(checked_path(current_ref).read_bytes()).get(
                    'production_candidate_record'))


def revision_archive_sources(manifest_path, *, reference, checked_path):
    """Find exact old bytes only in the explicitly declared correction archives."""
    target=json.loads(checked_path(reference(manifest_path)).read_bytes())['canonical_source_sha256']
    result={}
    for plan_path in [LOADER_PLAN,*[stage[0] for stage in SOURCE_CORRECTIONS],FAILED_STORAGE_PLAN,CODEC_PLAN,ARRIVAL_PLAN,CALLER_PLAN,AFFINITY_PLAN,CLOCK_PLAN,DIAG_PLAN]:
        plan=json.loads(checked_path(reference(plan_path)).read_bytes())
        predecessor=json.loads(checked_path(plan['previous_manifest']).read_bytes())['canonical_source_sha256']
        for path in plan.get('changed_sources',[]):
            if target.get(path)!=predecessor.get(path):
                continue
            archive=plan_path.parent/'before'/Path(path).name
            old=reference(archive)
            if old['sha256']!=target[path]:
                raise ValueError('declared exact revision archive differs: '+path)
            result[path]=archive
    prepare=prepare_transition_exact()
    predecessor=json.loads(checked_path(prepare['previous_source']).read_bytes())['canonical_source_sha256']
    for path,ref in prepare['archive'].items():
        if target.get(path)==predecessor.get(path):
            archive=checked_path(ref)
            if ref['sha256']!=target[path]:
                raise ValueError('exact PREPARE predecessor archive differs: '+path)
            result[path]=archive
    name = str(OBSERVER_WRITER)
    old = _read_bound(reference(OBSERVER_BASELINE_MANIFEST))
    if target.get(name) == old['canonical_source_sha256'][name]:
        result[name] = checked_path(_observer_archive())
    return result


def retained_newly_changed_source(*, source, manifest_ref, frozen, campaign,
                                 reference, checked_path):
    """Exact archive fallback; old1263/1281 still keep their own byte versions."""
    path=source['path'];expected=source['sha256']
    if frozen.get(path)!=expected or source.get('expected_sha256')!=expected:
        raise ValueError('retained import does not match its own manifest')
    archives=revision_archive_sources(checked_path(manifest_ref),reference=reference,checked_path=checked_path)
    if path not in archives:
        return None
    archived=reference(archives[path])
    if archived['sha256']!=expected:
        raise ValueError('new archive does not preserve retained executed bytes')
    return dict(original_path=path,source_manifest=manifest_ref,verified=archived,
        archived=True,current_source=reference(path),historical_test_reexecuted=False,
        archive_basis='exact predecessor SHA equals the historical execution own manifest SHA')


def production_fixture_correction_transition(stage, *, reference, checked_path, source_delta):
    """Each separately sealed fixture correction preserves its failed predecessor."""
    plan_path,before_path,after_path,changed_path=stage
    before_ref=reference(before_path);after_ref=reference(after_path)
    plan_ref=reference(plan_path);plan=json.loads(checked_path(plan_ref).read_bytes())
    changed=str(changed_path)
    if (plan.get('previous_manifest')!=before_ref
            or set(plan.get('changed_sources',[]))!={changed} or plan.get('added_sources')!=[]):
        raise ValueError('single fixture-only correction declaration differs: '+str(plan_path))
    before=json.loads(checked_path(before_ref).read_bytes())
    after=json.loads(checked_path(after_ref).read_bytes())
    old=before['canonical_source_sha256'];new=after['canonical_source_sha256']
    archive=reference(plan_path.parent/'before'/changed_path.name)
    if archive['sha256']!=old[changed]:
        raise ValueError('failed predecessor fixture bytes are not preserved exactly')
    proposal=plan.get('proposal')
    if (plan.get('schema')!=1 or plan.get('before')!=archive
            or plan.get('source_manifest')!=after_ref
            or plan.get('algorithm_sources_unchanged') is not True
            or plan.get('physical_parameters_unchanged') is not True
            or proposal!=reference(plan_path.parent/'proposal'/changed_path.name)
            or reference(checked_path(proposal))['sha256']!=new[changed]):
        raise ValueError('fixture-only correction exact before/proposal/scope differs from its new source')
    failed_ref=plan.get('failed_checks')
    failed=json.loads(checked_path(failed_ref).read_bytes())
    if (failed.get('all_passed') is not False or failed.get('source_manifest')!=before_ref
            or Path(failed_ref['path']).parent.parent!=C):
        raise ValueError('fixture correction failed predecessor was omitted or relabelled')
    archives=revision_archive_sources(after_path,reference=reference,checked_path=checked_path)
    transition=source_delta(before_path,after_path,changed={changed},added=set(),archived=archives)
    ignored={'canonical_source_sha256','retained_runtime_source_bindings'}
    if {k:v for k,v in before.items() if k not in ignored}!={
            k:v for k,v in after.items() if k not in ignored}:
        raise ValueError('fixture-only correction changed unrelated manifest policy/selection metadata')
    retained_key='retained_runtime_source_bindings'
    if (retained_key in before)!=(retained_key in after):
        raise ValueError('fixture-only correction added or removed retained source-binding metadata')
    retained_before=before.get(retained_key,{})
    retained_after=after.get(retained_key,{})
    if not isinstance(retained_before,dict) or not isinstance(retained_after,dict):
        raise ValueError('retained runtime source bindings must remain exact dictionaries')
    expected_retained=dict(retained_before)
    if changed in expected_retained:
        if expected_retained[changed]!=old[changed]:
            raise ValueError('retained original fixture binding differs from its own canonical old source')
        expected_retained[changed]=new[changed]
    if retained_after!=expected_retained:
        raise ValueError('retained source bindings changed beyond the same declared fixture path and new SHA')
    return dict(transition=transition,source_plan=plan_ref,before_fixture=archive,
        retained_runtime_source_binding_updated=changed in retained_before,
        failed_source_manifest_retained=before_ref,failed_checks_retained=failed_ref,
        failed_tests_relabelled_as_passed=False,
        production_candidate_or_runtime_code_changed=False)


def verify_historical_loader_import(source, manifest_ref, *, reference, checked_path,
                                    revision_archive_sources):
    """Require recorded SHA == expected SHA == own frozen manifest == byte SHA.

    The current file is only one possible byte witness. On a later authorized
    revision, consult the reviewer's explicitly declared archive resolver. That
    resolver has to validate the source transition and exact predecessor SHA;
    arbitrary caller-supplied alternate paths or replacement hashes are absent
    from this interface. Its archive is rehashed here before being accepted.
    """
    if not isinstance(source, dict) or source.get('category') != 'project':
        raise ValueError('historical loader verifier accepts project imports only')
    path = source.get('path')
    expected = source.get('sha256')
    if (not isinstance(path, str) or not path
            or not isinstance(expected, str) or len(expected) != 64
            or any(character not in '0123456789abcdef' for character in expected)
            or source.get('expected_sha256') != expected):
        raise ValueError('historical loader recorded/expected source identity differs')
    original_path = Path(path)
    if not original_path.is_absolute() or original_path.resolve() != original_path:
        raise ValueError('historical loader original import path is not canonical')
    manifest_path = checked_path(manifest_ref)
    manifest_raw = manifest_path.read_bytes()
    if hashlib.sha256(manifest_raw).hexdigest() != manifest_ref['sha256']:
        raise ValueError('historical loader execution manifest changed during read')
    manifest = json.loads(manifest_raw)
    frozen = manifest.get('canonical_source_sha256')
    if not isinstance(frozen, dict) or frozen.get(path) != expected:
        raise ValueError('historical loader import is not frozen by its own execution manifest: ' + path)

    try:
        current = reference(original_path)
    except FileNotFoundError:
        current = None
    if current is not None and current['sha256'] == expected:
        checked_path(current)
        checked_path(manifest_ref)
        return dict(original_import_path=path, execution_manifest=manifest_ref,
            recorded_sha256=expected, expected_sha256=expected,
            verified_bytes=current, archived=False, current_source=current,
            byte_evidence_basis='current file equals exact historical execution SHA',
            original_import_path_changed=False, historical_test_reexecuted=False,
            current_code_equivalence_claimed=False)

    # Never weaken the expected SHA to match the new file. The resolver must
    # return a predecessor archive for this exact execution manifest/path pair.
    archives = revision_archive_sources(manifest_path, reference=reference,
        checked_path=checked_path)
    archive = archives.get(path)
    if archive is None:
        raise ValueError('historical loader bytes changed without a declared exact archive: ' + path)
    archive = Path(archive)
    if (not archive.is_absolute() or archive.resolve(strict=True) != archive
            or archive == original_path):
        raise ValueError('historical loader archive is not a separate canonical byte witness')
    archived = reference(archive)
    if archived['sha256'] != expected:
        raise ValueError('historical loader archive differs from original execution manifest/import SHA: ' + path)
    # Check both the selected archive and the manifest again after resolution;
    # a resolver cannot silently swap the frozen manifest or mutate the witness.
    checked_path(manifest_ref)
    checked_path(archived)
    return dict(original_import_path=path, execution_manifest=manifest_ref,
        recorded_sha256=expected, expected_sha256=expected,
        verified_bytes=archived, archived=True, current_source=current,
        byte_evidence_basis='declared predecessor archive matches exact historical execution SHA',
        original_import_path_changed=False, historical_test_reexecuted=False,
        current_code_equivalence_claimed=False)



def verify_loader_checks(binding):
    """Require all actual collection, execution, default-off and probe evidence."""
    root=LOADER_CHECKS.parent
    summary_ref=reference(LOADER_CHECKS)
    summary=json.loads(checked_path(summary_ref).read_bytes())
    active_ref=reference(RETAINED_COMMON_SOURCE)
    active=json.loads(checked_path(active_ref).read_bytes())
    criterion_ref=reference(root/'criteria.json')
    criterion=json.loads(checked_path(criterion_ref).read_bytes())
    default_ref=reference(root/'defaultoff_source_manifest.json')
    default=json.loads(checked_path(default_ref).read_bytes())
    expected_default=dict(active)
    selection=expected_default.pop('production_candidate_record')
    _require_review(default==expected_default and selection==binding['record'],
        'default-off manifest changed canonical sources or anything besides removing the explicit selection')
    for item in (summary,criterion):
        _require_review(item.get('schema')==1 and item.get('source_manifest')==active_ref
            and item.get('plan')==reference(LOADER_PLAN)
            and item.get('correction_plan')==reference(LOADER_CORRECTION_PLAN)
            and item.get('probe_correction_plan')==reference(LOADER_PROBE_CORRECTION_PLAN)
            and item.get('worker_fixture_correction_plan')==reference(WORKER_FIXTURE_CORRECTION_PLAN)
            and item.get('production_candidate_record')==selection,
            'loader check source/install/test/probe correction/selection binding differs')
    names=['test_production_candidate_loader.py','test_a_twin_evaluator.py','test_graph_process.py',
        'test_twin_boundary.py','test_closure_phase.py','test_qualification_scan_cache.py',
        'test_simulation_parameter_record.py','test_graph_ipc_wall_budget.py','test_direct_graph_pipe.py']
    historical_executable_byte_proofs={}
    def historical_executable_ref(path):
        path=str(path);expected=active['canonical_source_sha256'].get(path)
        proof=verify_historical_loader_import(dict(path=path,sha256=expected,
            expected_sha256=expected,category='project'),active_ref,
            reference=reference,checked_path=checked_path,
            revision_archive_sources=revision_archive_sources)
        historical_executable_byte_proofs[path]=proof
        # This is the original historical logical source ref, not a claim
        # that the live path still stores those bytes. Proof gives custody.
        return dict(path=path,sha256=expected)
    files=[historical_executable_ref(W/'simulation_validation'/name) for name in names]
    historical_runner_ref=historical_executable_ref(LOADER_CHECK_RUNNER)
    historical_probe_ref=historical_executable_ref(LOADER_REAL_PROBE)
    _require_review(summary.get('all_passed') is True
        and summary.get('criteria')==criterion_ref and summary.get('collection_complete') is True
        and summary.get('exact_collected_test_coverage') is True
        and positive_int(summary.get('total_cases'))
        and summary.get('total_cases')==summary.get('expected_total_cases')
        and summary.get('physical_steps_started_by_checks')==0
        and summary.get('complete_task_passed') is False and summary.get('hardware_connected') is False
        and criterion.get('defaultoff_manifest')==default_ref and criterion.get('files')==files
        and criterion.get('collect_before_execution') is True
        and criterion.get('maximum_parallel_workers')==8 and criterion.get('test_cpu_sets')==list(range(4,12))
        and criterion.get('outer_wall_budget_per_file_sec')==120.
        and criterion.get('expected_new_loader_cases')==64
        and criterion.get('old_441_reexecuted') is False and criterion.get('automatic_retry') is False
        and criterion.get('physical_steps')==0 and criterion.get('hardware_connected') is False,
        'loader checks failed, incomplete, changed their finite scope or omitted declared consumers')
    for ref in [*files,historical_runner_ref,historical_probe_ref]:
        _require_review(active['canonical_source_sha256'].get(ref['path'])==ref['sha256'],
            'loader check actual executable was not frozen under the active source: '+ref['path'])

    def load_inside(ref, expected):
        _require_review(ref==reference(expected),'loader evidence reference/expected output path differs: '+str(expected))
        path=checked_path(ref)
        _require_review(root in path.parents and path.resolve(strict=True)==path,
            'loader evidence escapes its exact canonical checks output')
        return json.loads(path.read_bytes())

    def isolated(row,output,manifest_ref,tail):
        iso_ref=reference(output/'isolation_result.json')
        iso=load_inside(row.get('isolation'),output/'isolation_result.json')
        command_ref=reference(output/'command.json')
        command=load_inside(command_ref,output/'command.json')
        _require_review(row.get('source_manifest')==manifest_ref and row.get('passed') is True
            and row.get('isolation_summary')==iso
            and iso.get('passed') is True and iso.get('returncode')==0
            and iso.get('source_manifest_sha256')==manifest_ref['sha256']
            and not iso.get('source_changed') and not iso.get('import_violations') and not iso.get('boundary_attempts')
            and iso.get('sandbox',{}).get('private_namespace_verified') is True
            and iso.get('seccomp',{}).get('installed') is True
            and iso.get('seccomp',{}).get('network_syscalls_permitted') is False
            and command.get('manifest')==manifest_ref['path']
            and command.get('manifest_sha256')==manifest_ref['sha256']
            and command.get('output')==str(output) and command.get('timeout_sec')==120.
            and command.get('hardware_access') is False and command.get('production_writable') is False
            and command.get('network_permitted') is False
            and isinstance(command.get('command'),list) and command['command'][-len(tail):]==tail,
            'actual loader collect/run/probe command, isolation or source binding failed')
        audits=sorted(output.glob('imports.*.json'))
        _require_review(audits and len(audits)==iso.get('imported_source_audits'),
            'actual loader import audits absent or count differs')
        verified={};historical_source_proofs={}
        for path in audits:
            audit=load_inside(reference(path),path)
            _require_review(audit.get('complete') is True and not audit.get('violations'),
                'actual loader import audit incomplete')
            for source in audit.get('sources',[]):
                p=source['path'];sha=source.get('sha256')
                if source.get('category')=='project':
                    proof=verify_historical_loader_import(source,manifest_ref,
                        reference=reference,checked_path=checked_path,
                        revision_archive_sources=revision_archive_sources)
                    _require_review(active['canonical_source_sha256'].get(p)==sha,
                        'loader check actual project import was not frozen: '+p)
                    verified[p]=proof['verified_bytes']
                    historical_source_proofs[p]=proof
                else:
                    # Bootstrap copies are owned by the actual old execution;
                    # keep their original direct byte check and root boundary.
                    _require_review(sha==source.get('expected_sha256') and reference(p)['sha256']==sha,
                        'loader bootstrap actually imported different source bytes: '+p)
                    _require_review(source.get('category')=='runner_bootstrap'
                        and output/'bootstrap' in Path(p).parents,
                        'unknown loader check import source category/root')
        return dict(isolation=iso_ref,command=command_ref,imports=[reference(p) for p in audits],
            actual_project_sources=verified,historical_project_source_proofs=historical_source_proofs,
            historical_execution_manifest=manifest_ref,historical_checks_reexecuted=False,
            archived_bytes_do_not_qualify_changed_runtime_code=True)

    def inventory(ref,output,name):
        data=load_inside(ref,output/'test_inventory.json')
        ids=data.get('collected_case_ids')
        _require_review(isinstance(ids,list) and ids and all(isinstance(x,str)
            and x.startswith('simulation_validation/'+name+'::') for x in ids)
            and len(ids)==len(set(ids)) and data.get('collected')==len(ids)
            and data.get('exitstatus')==0 and data.get('source_manifest')==default_ref['path']
            and data.get('physical_steps_started_by_runner')==0 and data.get('hardware_connected') is False,
            'actual loader collect/run inventory changed file, source, count or exit status')
        return ids

    def junit_key(nodeid):
        parts=nodeid.split('::')
        return parts[0][:-3].replace('/','.')+''.join('.'+p for p in parts[1:-1])+'::'+parts[-1]

    collected_ref=reference(root/'collected_cases.json')
    collected=load_inside(summary.get('collected'),root/'collected_cases.json')
    collect_rows=collected.get('groups');run_rows=summary.get('groups')
    _require_review(isinstance(collect_rows,list) and isinstance(run_rows,list)
        and [r.get('test_file') for r in collect_rows]==names
        and [r.get('test_file') for r in run_rows]==names
        and collected.get('collection_complete') is True and collected.get('exact_distinct') is True,
        'loader exact nine collect/run file assignments incomplete or duplicated')
    all_ids=[];actual_junit=[];group_proofs=[]
    for index,(name,collect_row,run_row) in enumerate(zip(names,collect_rows,run_rows)):
        collect_output=root/('collect_%02d'%index);run_output=root/('run_%02d'%index)
        _require_review(collect_row.get('output')==str(collect_output)
            and run_row.get('output')==str(run_output),
            'loader collect/run owner output differs')
        collect_iso=isolated(collect_row,collect_output,default_ref,
            [str(LOADER_CHECK_RUNNER),'--test-file',name,'--collect-only'])
        run_iso=isolated(run_row,run_output,default_ref,[str(LOADER_CHECK_RUNNER),'--test-file',name])
        ids=inventory(collect_row.get('collected_nodeids'),collect_output,name)
        run_ids=inventory(run_row.get('run_inventory'),run_output,name)
        expected_ids=[junit_key(x) for x in ids]
        expected=load_inside(run_row.get('collected_junit_ids'),root/('expected_junit_%02d.json'%index))
        _require_review(run_ids==ids and run_row.get('collected_nodeids')==collect_row.get('collected_nodeids')
            and all(row.get('nodeids')==ids and row.get('case_ids')==expected_ids
                and row.get('cases')==len(ids) for row in (collect_row,run_row))
            and expected==dict(kind='expected_junit_ids_derived_from_actual_collected_nodeids',
                nodeids=ids,case_ids=expected_ids)
            and run_row.get('exact_group_coverage') is True,
            'loader run/collection IDs or actual-derived JUnit mapping differ')
        xml_ref=run_row.get('junit');xml=checked_path(xml_ref)
        _require_review(xml_ref==reference(run_output/'junit.xml'),
            'loader JUnit path or bytes differ')
        cases=list(__import__('xml.etree.ElementTree',fromlist=['parse']).parse(xml).getroot().iter('testcase'))
        actual=[case.get('classname','')+'::'+case.get('name','') for case in cases]
        _require_review(cases and len(actual)==len(set(actual))
            and not any(any(child.tag in ('failure','error','skipped') for child in case) for case in cases)
            and collections.Counter(actual)==collections.Counter(expected_ids)
            and run_row.get('actual_junit_ids')==actual
            and run_row.get('junit_counts')==dict(tests=len(ids),failures=0,errors=0,skipped=0),
            'loader actual JUnit failures/errors/skips or missing/duplicate test execution')
        if index==0:
            _require_review(len(ids)==criterion['expected_new_loader_cases'],
                'loader newly collected unit case count differs from its frozen declaration')
        all_ids.extend(ids);actual_junit.extend(actual)
        group_proofs.append(dict(test_file=name,collected_nodeids=collect_row['collected_nodeids'],
            run_inventory=run_row['run_inventory'],junit=xml_ref,cases=len(ids),
            collection=collect_iso,execution=run_iso,source_manifest=default_ref))
    _require_review(len(all_ids)==len(set(all_ids))==collected.get('total_cases')==summary['expected_total_cases']
        and len(actual_junit)==len(set(actual_junit))==summary['total_cases'],
        'loader complete exact collection/execution coverage differs')

    probe=summary.get('real_import_probe',{});probe_output=root/'real_import_probe'
    probe_iso=isolated(probe,probe_output,active_ref,[str(LOADER_REAL_PROBE)])
    result_ref=reference(probe_output/'results.json')
    result=load_inside(probe.get('result'),probe_output/'results.json')
    _require_review(result.get('passed') is True and result.get('binding')==binding
        and result.get('cases')==[dict(domain=d,provider_calls=1,unchanged_constructed_sample=True)
            for d in ('physical','wire')]
        and result.get('provider_rejection_preserved') is True and result.get('actual_candidate_sources') is True
        and all(result.get(k)==0 for k in ('physical_steps','typed_submissions'))
        and all(result.get(k) is False for k in ('live_provider_authority_claimed','hardware_connected','complete_task_passed'))
        and result.get('helper')==historical_probe_ref,
        'actual import/helper probe did not preserve its explicitly constructed/no-motion scope')
    processes,rows=verify_candidate_process_imports(probe_output,binding,require_calls=True)
    _require_review(len(processes)==1 and len(rows)==3
        and processes[0]['import_receipt']==result.get('import_receipt')
        and processes[0]['calls']==3 and processes[0]['successful_calls']==2 and processes[0]['rejected_calls']==1
        and [r['record']['reference_domain'] for r in rows]==['physical','wire','wire']
        and [r['record']['accepted'] for r in rows]==[True,True,False]
        and rows[2]['record'].get('exception_type')=='ValueError'
        and rows[2]['record'].get('reason')=='declared injected provider rejection'
        and result.get('audit_status')==json.loads(checked_path(processes[0]['summary']).read_bytes()),
        'real import probe did not actually record both domains and the same third-call rejection')
    mixin=binding['actual_module_sources']['alicia_flexible_grasp.robot.contact_linear_compensation']
    _require_review(result.get('gateway_import')==dict(
        handler_module='alicia_flexible_grasp.robot.contact_linear_compensation',
        handler_code_filename=mixin['path'],source=mixin,helper_is_observed_production_function=True),
        'actual import probe inherited a different handler/helper')
    return dict(summary=summary_ref,criteria=criterion_ref,active_manifest=active_ref,
        defaultoff_manifest=default_ref,collected=collected_ref,total_cases=len(all_ids),
        new_loader_cases=group_proofs[0]['cases'],retained_consumer_cases=sum(p['cases'] for p in group_proofs[1:]),
        defaultoff_changes_only_explicit_selection=True,groups=group_proofs,
        actual_import_probe=dict(result=result_ref,isolation=probe_iso,processes=processes,calls=rows),
        historical_executable_byte_proofs=historical_executable_byte_proofs,
        historical_executable_records_are_not_live_path_claims=True,
        unit_or_constructed_probe_is_not_world_success=True)


def verify_resume_request():
    ref=reference(C/'resume_r1513/authorization.json')
    request=json.loads(checked_path(ref).read_bytes())
    _require_review(request.get('schema')==1 and request.get('user_request')=='继续按照要求推进'
        and request.get('new_user_deadline') is None and request.get('timed_pause_request') is None
        and request.get('expired_deadline_not_reused') is True
        and request.get('automatic_resume') is False and request.get('hardware_connected') is False
        and request.get('lift_tested') is False and request.get('source_manifest')==reference(RESUME_SOURCE),
        'actual explicit resume or expired deadline handling differs')
    return dict(reference=None,resume=ref,deadline_utc=None,automatic_resume=False)


def _require_review(ok, reason):
    if not ok:
        raise ValueError(reason)


def production_candidate_binding():
    manifest=json.loads(checked_path(reference(MANIFEST)).read_bytes())
    ref=manifest.get('production_candidate_record')
    _require_review(isinstance(ref,dict) and set(ref)=={'path','sha256'},'production candidate manifest reference missing')
    path=checked_path(ref)
    _require_review(path.parent==LOADER_PLAN.parent,'production candidate record escapes the frozen source plan')
    record=json.loads(path.read_bytes())
    keys={'schema','kind','policy','candidate_root','modules','original_sources','patch',
          'targeted_checks','hardware_connected','production_applied'}
    _require_review(set(record)==keys and type(record['schema']) is int and record['schema']==1
        and record['kind']=='isolated_production_module_candidate'
        and record['policy']=='mapped_contact_geometry_baseline_v1'
        and record['hardware_connected'] is False and record['production_applied'] is False,
        'production candidate record schema/scope differs')
    root=W/'.runtime/simulation_resume_r1017/production_repair_candidate_r1382'
    _require_review(record['candidate_root']==str(root),'production candidate root differs')
    robot=root/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot'
    package='alicia_flexible_grasp.robot'
    modules={package+'.'+name:reference(robot/(name+'.py')) for name in
             ('contact_geometry_baseline','contact_linear_compensation')}
    original=reference(W/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/contact_linear_compensation.py')
    loader=reference(W/'simulation_validation/production_candidate_loader.py')
    _require_review(record['modules']==modules and record['original_sources']=={original['path']:original['sha256']}
        and record['patch']==reference(root/'production_candidate.patch')
        and record['targeted_checks']==reference(C/'production_candidate_checks_r1383/results.json'),
        'candidate actual modules, retained original, patch or targeted checks differ')
    for bound in [ref,loader,original,*modules.values()]:
        _require_review(manifest['canonical_source_sha256'].get(bound['path'])==bound['sha256'],
            'candidate source/record was not frozen: '+bound['path'])
    checks=json.loads(checked_path(record['targeted_checks']).read_bytes())
    _require_review(checks.get('all_passed') is True and checks.get('exact_collected_test_coverage') is True
        and checks.get('total_collected')==checks.get('total_executed')==441
        and all(checks.get(k)==0 for k in ('total_failures','total_errors','total_skipped'))
        and checks.get('candidate_patch_applied') is False and checks.get('production_deployed') is False,
        'retained441 production candidate source-bound tests incomplete')
    criterion=json.loads(checked_path(checks['criteria']).read_bytes())
    _require_review(criterion.get('candidate_patch')==record['patch']
        and all(criterion.get('candidate_sources',{}).get(v['path'])==v['sha256'] for v in modules.values()),
        'retained441 tested different candidate bytes')
    test_runs=[r for r in checks.get('records',[]) if r.get('stage')=='run']
    expected_modules={k.rsplit('.',1)[1]:v for k,v in modules.items()}
    _require_review(len(test_runs)==9 and all(r.get('complete') is True
        and r.get('isolation',{}).get('passed') is True and r.get('modules')==expected_modules for r in test_runs),
        'retained441 did not actually load both candidate modules in all nine groups')
    binding=dict(policy=record['policy'],record=ref,actual_module_sources=modules,
        retained_original_mixin=original,loader_source=loader)
    return manifest,ref,record,binding


def _candidate_function_source_sha(path):
    text=Path(path).read_text();tree=ast.parse(text)
    funcs=[n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='geometry_baseline']
    _require_review(len(funcs)==1,'candidate baseline function is not unique')
    n=funcs[0]
    return hashlib.sha256(''.join(text.splitlines(True)[n.lineno-1:n.end_lineno]).encode()).hexdigest()


def verify_candidate_process_imports(root, expected_binding, snapshot_reader=None, require_calls=False):
    """Validate complete, actual per-PID imports/calls without creating old audits."""
    root=Path(root)
    imports=sorted(root.rglob('production_candidate_calls/*/import.json'))
    _require_review(0<len(imports)<=32,'actual candidate per-process import receipts missing or unbounded')
    package='alicia_flexible_grasp.robot'
    helper=expected_binding['actual_module_sources'][package+'.contact_geometry_baseline']
    expected_function_sha=_candidate_function_source_sha(helper['path'])
    all_rows=[];processes=[]
    def read_path(path):
        path=Path(path)
        _require_review(root in path.parents and path.resolve(strict=True)==path,
            'candidate process evidence escapes canonical task/qualification output')
        if snapshot_reader is not None:
            return snapshot_reader(str(path.relative_to(P)),required=True)
        return json.loads(checked_path(reference(path)).read_bytes())
    for path in imports:
        imp=read_path(path);directory=path.parent;pid=imp.get('pid')
        _require_review(positive_int(pid) and directory.name==str(pid)
            and imp.get('schema')==1 and imp.get('kind')=='actual_production_candidate_import'
            and all(imp.get(k)==v for k,v in expected_binding.items())
            and imp.get('original_function_code_filename')==helper['path']
            and imp.get('original_function_source_sha256')==expected_function_sha
            and imp.get('actual_helper_module')==package+'.contact_geometry_baseline'
            and imp.get('maximum_call_records')==128 and imp.get('import_is_not_execution_proof') is True
            and imp.get('observer_modifies_arguments') is False,
            'actual candidate process import binding/source identity differs')
        summary=read_path(directory/'summary.json')
        count=summary.get('calls_seen')
        _require_review(type(count) is int and 0<=count<=128
            and summary.get('schema')==1 and summary.get('kind')=='transparent_production_candidate_call_summary'
            and summary.get('pid')==pid and summary.get('record')==expected_binding['record']
            and summary.get('import_receipt')==reference(path)
            and summary.get('recorded_calls')==count and summary.get('completed_calls')==count
            and type(summary.get('successful_calls')) is int and type(summary.get('rejected_calls')) is int
            and summary['successful_calls']+summary['rejected_calls']==count
            and summary.get('maximum_call_records')==128 and summary.get('overflow') is False
            and summary.get('audit_errors')==[] and summary.get('audit_error') is False
            and summary.get('complete') is True and summary.get('inflight_calls')==0,
            'candidate observation summary incomplete, failed or overflowed')
        files=sorted(directory.glob('call_*.json'))
        _require_review([f.name for f in files]==['call_%06d.json'%n for n in range(1,count+1)],
            'candidate call records absent, duplicated or noncontiguous')
        rows=[]
        for number,file in enumerate(files,1):
            row=read_path(file)
            _require_review(row.get('schema')==1 and row.get('kind')=='transparent_production_candidate_call'
                and row.get('pid')==pid and row.get('call_sequence')==number
                and positive_int(row.get('thread_id')) and row.get('record')==expected_binding['record']
                and row.get('observer_source')==expected_binding['loader_source']
                and row.get('callee_source')==helper
                and row.get('original_function_code_filename')==helper['path']
                and row.get('original_invocations')==1 and row.get('observer_modified_arguments') is False
                and all(row.get(k) is False for k in ('trajectory_modified','sample_modified','source_timestamps_changed'))
                and not any(k in row for k in ('before_snapshot_error','after_snapshot_error','hold_snapshot_error')),
                'candidate call did not preserve real callee/arguments/input bytes')
            _require_review(type(row.get('accepted')) is bool,'candidate accepted verdict is not explicit')
            if row['accepted']:
                _require_review(row.get('returned_value_is_original_result') is True
                    and row.get('same_exception_rethrown') is False,
                    'accepted helper did not preserve its original return object')
            else:
                _require_review(row.get('returned_value_is_original_result') is False
                    and row.get('same_exception_rethrown') is True
                    and isinstance(row.get('exception_type'),str) and row['exception_type']
                    and isinstance(row.get('exception_module'),str) and isinstance(row.get('reason'),str),
                    'helper rejection did not preserve the original exception')
            snapshot_keys=('reference_domain','trajectory_sha256','sample_sha256','source_bias_sha256','binding_id',
                'epoch_ns','context_epoch_ns','live_control_epoch_ns','joint_names','first_waypoint_positions',
                'first_waypoint_velocities','first_waypoint_accelerations','frozen_source_start',
                'original_start_tolerance_rad','provider','source_stamps')
            _require_review(isinstance(row.get('after'),dict)
                and all(row.get(k)==row['after'].get(k) for k in snapshot_keys),
                'candidate before/after app-input snapshot differs')
            rows.append(dict(pid=pid,index=number,path=str(file),reference=reference(file),record=row))
        _require_review(sum(r['record']['accepted'] for r in rows)==summary['successful_calls'],
            'candidate accepted/rejected counts differ from call rows')
        processes.append(dict(pid=pid,import_receipt=reference(path),summary=reference(directory/'summary.json'),
            calls=count,successful_calls=summary['successful_calls'],rejected_calls=summary['rejected_calls']))
        all_rows.extend(rows)
    _require_review(not require_calls or all_rows,'actual candidate module imports did not execute any helper call')
    return processes,all_rows


def verify_actual_production_candidate(read,actual_config,graph,graph_configuration,launch):
    manifest,record_ref,record,binding=production_candidate_binding()
    runtime=json.loads(checked_path(reference(RUNTIME_PLAN)).read_bytes())
    render=json.loads(checked_path(reference(RENDER/'session.json')).read_bytes())
    command=read('command.json',required=True)
    round_configuration=read('round_00/configuration_criteria.json',required=True)
    for item in (launch,runtime,render):
        _require_review(item.get('production_candidate_record')==record_ref,
            'task/runtime/render did not bind the declared production candidate')
    for item in (actual_config,round_configuration,graph_configuration,graph.get('status',{})):
        _require_review(isinstance(item,dict) and item.get('contact_geometry_baseline_candidate') is False,
            'old geometry AST candidate remained enabled with ordinary production candidate')
    for argv in (launch.get('argv'),command.get('command')):
        _require_review(isinstance(argv,list) and '--contact-geometry-baseline-candidate' not in argv,
            'old baseline AST CLI candidate remained enabled')
    _require_review(not (G/'contact_geometry_baseline_candidate').exists(),
        'old AST baseline evidence exists in new production-only candidate task')
    gateway=read('production_graph/production_candidate_gateway_import.json',required=True)
    status=graph.get('status',{})
    _require_review(graph_configuration.get('production_candidate_binding')==binding
        and status.get('production_candidate_binding')==binding and gateway.get('binding')==binding
        and gateway.get('old_contact_geometry_baseline_candidate') is False
        and gateway.get('module_import_is_not_execution_proof') is True,
        'actual graph/gateway ordinary production module binding differs')
    imported=gateway['import_receipt'];import_path=checked_path(imported)
    _require_review(P in import_path.parents and graph_configuration.get('production_candidate_import')==imported
        and status.get('production_candidate_import')==imported,
        'graph/gateway disagree about their actual process import receipt')
    actual=gateway.get('actual_gateway',{})
    mixin=binding['actual_module_sources']['alicia_flexible_grasp.robot.contact_linear_compensation']
    _require_review(actual.get('handler_module')=='alicia_flexible_grasp.robot.contact_linear_compensation'
        and actual.get('handler_code_filename')==mixin['path'] and actual.get('source')==mixin
        and actual.get('helper_is_observed_production_function') is True,
        'actual gateway inherited another handler or baseline implementation')
    processes,rows=verify_candidate_process_imports(P,binding,read,require_calls=True)
    graph_process=[p for p in processes if p['import_receipt']==imported]
    _require_review(len(graph_process)==1,'actual graph process missing from candidate imports')
    graph_summary=json.loads(checked_path(graph_process[0]['summary']).read_bytes())
    _require_review(status.get('production_candidate_audit_status')==graph_summary,
        'final graph candidate summary disagrees with complete per-process calls')
    def vector(x):
        return isinstance(x,(list,tuple)) and len(x)==6 and all(type(v) in (int,float) and math.isfinite(v) for v in x)
    def sha(x):
        return isinstance(x,str) and len(x)==64 and all(c in '0123456789abcdef' for c in x)
    groups=collections.defaultdict(lambda:collections.defaultdict(list))
    for entry in rows:
        row=entry['record']
        if row['accepted'] is not True:
            continue
        hold=row.get('hold',{});domain=row.get('reference_domain')
        _require_review(domain in ('physical','wire')
            and row.get('joint_names')==['Joint%d'%j for j in range(1,7)]
            and positive_int(row.get('epoch_ns')) and row.get('context_epoch_ns')==row['epoch_ns']
            and row.get('live_control_epoch_ns')==row['epoch_ns'] and isinstance(row.get('binding_id'),str) and row['binding_id']
            and all(sha(row.get(k)) for k in ('trajectory_sha256','sample_sha256','source_bias_sha256'))
            and all(vector(hold.get(k)) for k in ('positions','velocities','accelerations'))
            and all(v==0 for k in ('velocities','accelerations') for v in hold[k])
            and vector(row.get('first_waypoint_positions')) and vector(row.get('frozen_source_start'))
            and row.get('original_start_tolerance_rad')==1e-9
            and row.get('provider')=='_observation_reference_for_domain'
            and all(abs(a-b)<=1e-9 for a,b in zip(hold['positions'],row['first_waypoint_positions']))
            and all(abs(a-b)<=1e-9 for a,b in zip(hold['positions'],row['frozen_source_start'])),
            'accepted actual production helper lacks original live hold/start/model/domain proof')
        key=(entry['pid'],row['binding_id'],row['epoch_ns'],row['source_bias_sha256'],row['sample_sha256'])
        groups[key][domain].append(entry)
    planned=[]
    for log in graph.get('logs',[]):
        args=log.get('args',[])
        if args and str(args[0]).startswith('Contact linear compensation planned:') and len(args)>1:
            planned.append(dict(source_ns=log.get('now_ns'),evidence=json.loads(args[1])))
    matched=[]
    for key,domains in groups.items():
        for physical in domains.get('physical',[]):
            for wire in domains.get('wire',[]):
                ph=physical['record'];wr=wire['record']
                for plan in planned:
                    evidence=plan['evidence'];following=evidence.get('following_reference',{})
                    if (following.get('domain')!='mapped_physical' or following.get('binding_id')!=key[1]
                            or following.get('source_bias_sha256')!=key[3]
                            or following.get('execution_authorized') is not False
                            or following.get('future_following_verified') is not False
                            or not positive_int(plan['source_ns']) or plan['source_ns']<key[2]
                            or evidence.get('compensated_trajectory_sha256')!=wr['trajectory_sha256']
                            or not all(vector(evidence.get(k)) for k in ('measured_start_positions_rad','command_start_positions_rad'))
                            or not vector(following.get('frozen_bias_rad'))):
                        continue
                    if (any(abs(a-b)>1e-9 for a,b in zip(evidence['measured_start_positions_rad'],ph['frozen_source_start']))
                            or any(abs(a-b)>1e-9 for a,b in zip(evidence['command_start_positions_rad'],wr['frozen_source_start']))
                            or any(abs((w-p)-b)>1e-12 for w,p,b in zip(wr['frozen_source_start'],ph['frozen_source_start'],following['frozen_bias_rad']))):
                        continue
                    matched.append(dict(pid=key[0],binding_id=key[1],epoch_ns=key[2],source_bias_sha256=key[3],
                        sample_sha256=key[4],physical_call=physical['reference'],wire_call=wire['reference'],
                        planned_source_ns=plan['source_ns'],following_evidence=following,
                        compensated_retimed_trajectory_sha256=wr['trajectory_sha256']))
    _require_review(matched,'no actual physical/wire production helper pair matches original mapped planning evidence')
    return dict(record=record_ref,binding=binding,gateway_import=reference(G/'production_candidate_gateway_import.json'),
        processes=processes,actual_calls=rows,matched_original_planning=matched,
        ordinary_production_modules_exercised=True,old_ast_candidate_enabled=False,
        observed_nonzero_retimed_firstpoint_derivatives=any(any(v!=0 for field in
            ('first_waypoint_velocities','first_waypoint_accelerations') for v in r['record'].get(field,[]))
            for r in rows if r['record']['accepted']),
        production_candidate_fixture_tests_are_not_world_success=True,
        counterfactual_full_original_task_reproduced=False,
        metadata_replaces_original_closed_plan_or_contacts=False)


def verify_fresh_production_qualification(read,actual_config,graph_config,parameter_path):
    manifest,record_ref,record,binding=production_candidate_binding()
    reuse_proof=qualification_dependencies_current()
    master=json.loads(checked_path(reference(MASTER_PATH)).read_bytes())
    runtime=json.loads(checked_path(reference(RUNTIME_PLAN)).read_bytes())
    launch=json.loads(checked_path(reference(LAUNCH_ROOT/'criteria.json')).read_bytes())
    for active_record in (master,runtime,launch):
        _require_review(active_record.get('qualification_reexecuted') is False
            and active_record.get('fresh_qualification_case_count')==0
            and active_record.get('retained_qualification_case_count')==7
            and active_record.get('qualification_execution_manifest')==reference(QUALIFICATION_SOURCE),
            'retained qualification was relabelled as newly executed')
    qroot=QUALIFICATION_ROOT
    review_ref=reference(qroot/'results.json');review=json.loads(checked_path(review_ref).read_bytes())
    qref=reference(qroot/'qualification/qualification.json');q=json.loads(checked_path(qref).read_bytes())
    seal_ref=reference(qroot/'qualification/accepted_phase_qualification.json');seal=json.loads(checked_path(seal_ref).read_bytes())
    qcriterion_ref=reference(qroot/'criteria.json')
    qcriterion=json.loads(checked_path(qcriterion_ref).read_bytes())
    loader_checks_ref=reference(LOADER_CHECKS)
    loader_check_evidence=verify_loader_checks(binding)
    affinity=codec_prerequisites()
    _require_review(review.get('plan')==qcriterion.get('plan')==affinity['affinity_source_plan']
        and review.get('affinity_checks')==qcriterion.get('affinity_checks')==affinity['affinity_checks']
        and review.get('process_affinity_record')==qcriterion.get('process_affinity_record')==affinity['process_affinity_record']
        and review.get('source_manifest')==qcriterion.get('source_manifest')==reference(QUALIFICATION_SOURCE)
        and review.get('loader_checks')==loader_checks_ref and review.get('loader_checks_reexecuted') is False
        and review.get('production_candidate_record')==record_ref
        and qcriterion.get('maximum_entries')==1 and qcriterion.get('automatic_retry') is False
        and qcriterion.get('user_resume')==reference(C/'resume_r1513/authorization.json')
        and qcriterion.get('cpus')==[8,9] and qcriterion.get('actual_role_policy_exercised') is False,
        'fresh affinity qualification did not bind current source and historical loader evidence')
    iso=json.loads(checked_path(seal['isolation_result']).read_bytes())
    command=json.loads(checked_path(seal['command']).read_bytes())
    _require_review(review.get('accepted') is True and review.get('fresh_case_count')==7
        and review.get('historical_model_reference_count')==31 and review.get('all_38_fresh') is False
        and review.get('parameter_record')==reference(parameter_path)
        and review.get('source_manifest')==reference(QUALIFICATION_SOURCE)
        and review.get('qualification')==qref and review.get('accepted_qualification')==seal_ref
        and seal.get('kind')=='simulation_closure_phase_acceptance' and seal.get('qualification')==qref
        and iso.get('passed') is True and iso.get('returncode')==0
        and iso.get('source_manifest_sha256')==reference(QUALIFICATION_SOURCE)['sha256']
        and not iso.get('source_changed') and not iso.get('import_violations') and not iso.get('boundary_attempts')
        and command.get('manifest')==str(QUALIFICATION_SOURCE) and command.get('manifest_sha256')==reference(QUALIFICATION_SOURCE)['sha256']
        and q.get('qualified') is True and q.get('checks') and all(q['checks'].values())
        and [x.get('role') for x in q.get('cases',[])]==['positive','repeat','collision_negative','contact_negative']
        and [x.get('role') for x in q.get('protocol_negatives',[])]==['stale','future','source_invalid']
        and q['binding']['parameter_sha256']==reference(parameter_path)['sha256']
        and q['binding'].get('contact_reference_policy')=='source_following_contact_closure_v1',
        'fresh seven-case candidate qualification/source/accepted envelope differs')
    previous_ref=reference(C/'simulation_speed_requalification_r1194/qualification/qualification.json')
    baseline=json.loads(checked_path(reference(C/'runtime_review_r1349/results.json')).read_bytes())
    _require_review(baseline.get('speed_requalification',{}).get('qualification')==previous_ref,
        'retained43 inventory differs from the original sealed A baseline qualification')
    previous=json.loads(checked_path(previous_ref).read_bytes())
    old_criterion=json.loads(checked_path(reference(C/'simulation_speed_requalification_r1194/criteria.json')).read_bytes())
    _require_review(qcriterion.get('argv')==old_criterion.get('argv')
        and qcriterion.get('immutable_request_refs')==old_criterion.get('immutable_request_refs'),
        'new seven-case qualification changed the retained requests or numeric qualification arguments')
    for frozen_input in qcriterion['immutable_request_refs'].values():
        checked_path(frozen_input)
    retained=set(previous['binding']['sources'])
    newrefs=[record_ref,binding['loader_source'],*binding['actual_module_sources'].values()]
    additions={r['path']:r['sha256'] for r in newrefs}
    sources=q['binding']['sources']
    _require_review(review.get('actual_qualification_source_count')==len(sources)
        and review.get('actual_candidate_sources')==newrefs,
        'new qualification summary differs from actual bound sources')
    _require_review(len(retained)==43 and set(sources)==retained|set(additions),
        'fresh qualification source/input inventory differs from retained originals plus actual candidate roles')
    executable=[];external=[]
    for path,sha in sources.items():
        _require_review(reference(path)['sha256']==sha,'fresh candidate qualification source changed: '+path)
        if path in manifest['canonical_source_sha256']:
            _require_review(manifest['canonical_source_sha256'][path]==sha,
                'fresh qualification runtime source differs from current source manifest')
            executable.append(path)
        else:
            external.append(path)
    _require_review(all(sources.get(path)==sha for path,sha in additions.items()),
        'fresh qualification omitted actual candidate module/loader/record bytes')
    from simulation_validation.closure_phase import acceptance_envelope, qualification_checks, trace_identity
    accepted=acceptance_envelope(seal)
    _require_review(accepted==q,'new qualification envelope does not read back the same proof')
    reports=[];case_refs=[]
    for entry in q['cases']:
        report_path=checked_path(entry['result'])
        _require_review(qroot/'qualification'/entry['role'] in report_path.parents,
            'new qualification case report escapes its declared role')
        report=json.loads(report_path.read_bytes())
        report['return_wall_sec']=entry['return_wall_sec']
        identity=trace_identity(report)
        _require_review(identity==entry['physical_trace_sha256'],
            'new qualification real physical trace identity differs')
        report['physical_trace_sha256']=identity
        reports.append(report);case_refs.append(entry['result'])
    rechecked=qualification_checks(reports)
    _require_review(rechecked.get('qualified') is True
        and all(q.get(k)==v for k,v in rechecked.items()),
        'fresh qualification original physical/negative/repeat checks do not recompute')
    for entry in q['protocol_negatives']:
        protocol_path=checked_path(entry['result'])
        _require_review(qroot/'qualification'/entry['role'] in protocol_path.parents,
            'new protocol-negative report escapes its declared role')
        protocol=json.loads(protocol_path.read_bytes())
        _require_review(protocol.get('binding')==q['binding']
            and protocol.get('prediction_mj_step_calls')==0
            and protocol.get('response',{}).get('phase_ok') is False,
            'fresh invalid protocol request reached physics or returned a passing phase')
    qprocesses,qcalls=verify_candidate_process_imports(qroot/'qualification',binding,require_calls=False)
    boundary=read('production_graph/twin_boundary/configuration.json',required=True)
    closure=read('production_graph/closure_phase/configuration.json',required=True)
    evaluator=boundary['evaluator']
    _require_review(actual_config.get('closure_phase_qualification')==seal_ref
        and graph_config.get('closure_phase_qualification')==seal_ref
        and closure.get('qualification')==seal_ref and evaluator.get('phase_qualification')==seal_ref
        and evaluator.get('phase_qualified') is True and evaluator.get('binding')==q['binding']
        and evaluator.get('qualified_for_gate') is False and evaluator.get('hardware_connected') is False,
        'actual evaluator, graph and worker did not all use the newly sealed candidate qualification')
    return dict(review=review_ref,criteria=qcriterion_ref,loader_checks=loader_checks_ref,
        loader_check_evidence=loader_check_evidence,
        qualification=qref,accepted_qualification=seal_ref,
        fresh_case_count=0,retained_qualification_case_count=7,qualification_reexecuted=False,
        retained_dependency_proof=reuse_proof,qualification_execution_manifest=reference(QUALIFICATION_SOURCE),
        current_runtime_source_manifest=reference(MANIFEST),historical_model_reference_count=31,
        all_38_fresh=False,current_source_input_count=len(sources),retained_original_source_count=len(retained),
        actual_candidate_role_bindings=additions,verified_manifest_sources=sorted(executable),
        verified_external_inputs=sorted(external),actual_evaluator_binding=evaluator['binding'],
        actual_qualification_processes=qprocesses,qualification_helper_calls=len(qcalls),
        recomputed_original_case_checks=rechecked,physical_case_reports=case_refs,
        qualification_import_is_not_mapped_handler_execution=True,
        historical_model_controls_reexecuted=False,original_production_success_claimed=False)


# This fragment is inserted in the staged reviewer, never imported by a task.
PREPARE_PLAN = C/'prepare_delivery_plan_r1621/criteria.json'
PREPARE_PREDECESSOR = C/'source_manifest_r1592.json'
PREPARE_CHANGED = {str(W/'simulation_validation'/name) for name in (
    'a_physics_run.py','a_physics_worker.py','production_sensor_graph.py')}
PREPARE_ADDED = {str(W/'simulation_validation/prepare_delivery_candidate.py')}


def prepare_transition_exact():
    """Keep the old1592 snapshot and each exact replaced byte version."""
    proof=prepare_delivery_source_transition()
    if (proof['previous_source']!=reference(PREPARE_PREDECESSOR)
            or proof['source']!=reference(OBSERVER_BASELINE_MANIFEST)
            or set(proof['archive'])!=PREPARE_CHANGED
            or {r['path'] for r in proof['changed']}!=PREPARE_CHANGED
            or {r['path'] for r in proof['added']}!=PREPARE_ADDED):
        raise ValueError('PREPARE source transition is not exactly three wiring files plus one candidate')
    before=json.loads(checked_path(proof['previous_source']).read_bytes())
    after=json.loads(checked_path(proof['source']).read_bytes())
    if ({k:v for k,v in before.items() if k!='canonical_source_sha256'}
            !={k:v for k,v in after.items() if k!='canonical_source_sha256'}):
        raise ValueError('PREPARE transition changed production or frozen selection records')
    for path,archive in proof['archive'].items():
        expected=W/'.runtime/simulation_resume_r1017/staging_resume_r1618/prepare_delivery_wiring/before'/Path(path).name
        if checked_path(archive)!=expected or archive['sha256']!=before['canonical_source_sha256'][path]:
            raise ValueError('PREPARE predecessor archive identity differs')
    return dict(proof,historical_tests_reexecuted=False,physical_steps=0)


def exact_prepare_original_derivative():
    """Rebuild the sole lexical wrapper without importing hardware/ROS code."""
    source=W/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/physical_reference_client.py'
    raw=source.read_text();tree=ast.parse(raw)
    classes=[n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='PhysicalReferenceLease']
    if len(classes)!=1:raise ValueError('original PhysicalReferenceLease class not unique')
    methods=[n for n in classes[0].body if isinstance(n,ast.FunctionDef) and n.name=='prepare']
    if len(methods)!=1 or methods[0].decorator_list:
        raise ValueError('original typed prepare callable shape differs')
    node=methods[0]
    original=''.join(raw.splitlines(True)[node.lineno-1:node.end_lineno])
    original_sha='c0a88b634e4a677abf0b8784ea837bc10e1d402d85019972b063a79d7972ac69'
    if hashlib.sha256(original.encode()).hexdigest()!=original_sha:
        raise ValueError('original prepare callable bytes differ from reviewed exact wrapper')
    original=textwrap.dedent(original)
    prefix=('    request = self._request(self.PREPARE)\n'
        '    driver = self._state(self._call(self.driver_call,deepcopy(request)),\n'
        '        (self.PREPARED,),baseline=True)\n')
    if original.count(prefix)!=1:raise ValueError('original first driver PREPARE block not unique')
    derived=original.replace(prefix,'    with _prepare_driver_guard(self):\n'+textwrap.indent(prefix,'    '))
    # Also establish the original enum values used in receipt validation.
    enum_assignments=[n for n in classes[0].body if isinstance(n,ast.Assign)
        and any(isinstance(t,ast.Tuple) and any(isinstance(x,ast.Name) and x.id=='LEGACY' for x in t.elts)
            for t in n.targets)]
    if (len(enum_assignments)!=1 or ast.dump(enum_assignments[0].value)
            !=ast.dump(ast.parse('range(8)',mode='eval').body)):
        raise ValueError('original phase enumeration shape differs')
    names=[x.id for x in enum_assignments[0].targets[0].elts]
    return source,original,derived,original_sha,names.index('LEGACY'),names.index('PREPARED')


def actual_prepare_delivery_evidence(read,actual_config,graph_config,graph):
    """Observe the candidate separately from the original32 task predicates."""
    transition=prepare_transition_exact();prerequisites=codec_prerequisites()
    records=[json.loads(checked_path(reference(path)).read_bytes()) for path in (
        MASTER_PATH,RUNTIME_PLAN,LAUNCH_ROOT/'criteria.json')]
    observed_ref=reference(C/'runtime_review_r1600/results.json')
    observed=json.loads(checked_path(observed_ref).read_bytes())
    if (observed.get('cleanup_complete') is not True or observed.get('review_error') is not None
            or observed.get('source_manifest')!=reference(PREPARE_PREDECESSOR)
            or observed.get('simulation_phase_success') is not False):
        raise ValueError('actual immediate failed1600 control must remain independently retained')
    for record in records:
        if (record.get('prepare_delivery_candidate') is not True
                or record.get('source_manifest')!=reference(MANIFEST)
                or record.get('selected_single_factor')!=B_FACTOR
                or record.get('observed_control_review')!=observed_ref
                or record.get('continuation')!=reference(ACTIVE_CONTINUATION)
                or record.get('standing_user_request_reference')!=record.get('continuation')
                or record.get('new_explicit_user_request_received') is not True):
            raise ValueError('PREPARE isolated single-factor/current authorization binding differs')
        for key in ('prepare_delivery_plan','prepare_delivery_checks','prepare_delivery_source_transition'):
            if record.get(key)!=prerequisites[key]:
                raise ValueError('PREPARE actual prerequisite differs: '+key)
    command=read('command.json',required=False)
    if not isinstance(command,dict):raise ValueError('actual PREPARE command missing')
    for argv in (records[-1].get('argv'),command.get('command')):
        option_once(argv,'--prepare-delivery-candidate')
    round_config=read('round_00/configuration_criteria.json',required=False)
    for config in (actual_config,round_config,graph_config,graph.get('status',{})):
        if not isinstance(config,dict) or config.get('prepare_delivery_candidate') is not True:
            raise ValueError('PREPARE actual owner/round/graph/status flag absent')
    directory=G/'prepare_delivery_candidate'
    configuration_ref=reference(directory/'configuration.json')
    cfg=json.loads(checked_path(configuration_ref).read_bytes())
    original_path,original,derived,original_sha,legacy,prepared=exact_prepare_original_derivative()
    module_ref=reference(W/'simulation_validation/prepare_delivery_candidate.py')
    frozen=json.loads(checked_path(reference(MANIFEST)).read_bytes())['canonical_source_sha256']
    original_ref=reference(original_path)
    if (cfg.get('schema')!=1 or cfg.get('policy')!='isolated_first_prepare_sdk_delivery_v1'
            or cfg.get('source')!=module_ref or cfg.get('original_source')!=original_ref
            or cfg.get('original_callable_sha256')!=original_sha
            or cfg.get('derivative')!=reference(directory/'derived_prepare.py')
            or cfg.get('source_wait_ns')!=100_000_000 or cfg.get('real_wall_wait_sec')!=2.
            or cfg.get('default')!='off'
            or any(cfg.get(k) is not False for k in ('original_deadlines_renewed',
                'original_driver_prepare_retried','physics_and_production_source_modified'))
            or any(frozen.get(ref['path'])!=ref['sha256'] for ref in (module_ref,original_ref))
            or (directory/'original_prepare.py').read_bytes()!=original.encode()
            or checked_path(cfg['derivative']).read_bytes()!=derived.encode()):
        raise ValueError('PREPARE actual sole original driver-call wrapper/source/configuration differs')
    runtime=json.loads(checked_path(reference(P/'production_graph_process/runtime.json')).read_bytes())
    pid=runtime.get('pid')
    if type(pid)is not int or pid<=0:raise ValueError('actual PREPARE graph PID invalid')
    audit_ref=reference(P/('imports.%d.json'%pid))
    audit=json.loads(checked_path(audit_ref).read_bytes())
    hits=[item for item in audit.get('sources',[]) if item.get('path')==module_ref['path']]
    if (audit.get('pid')!=pid or audit.get('complete') is not True or audit.get('violations')
            or len(hits)!=1 or hits[0].get('category')!='project'
            or hits[0].get('sha256')!=module_ref['sha256']
            or hits[0].get('expected_sha256')!=module_ref['sha256']):
        raise ValueError('PREPARE module was not actually imported by the bound graph process')
    native_ref=reference(G/'virtual_execution/physical_reference/events.jsonl')
    native=[json.loads(line) for line in checked_path(native_ref).read_bytes().splitlines() if line]
    files=sorted(directory.glob('[0-9][0-9][0-9][0-9][0-9][0-9].json'))
    if not files or [file.stem for file in files]!=['%06d'%i for i in range(1,len(files)+1)]:
        raise ValueError('PREPARE actual invocation records missing or non-contiguous')
    receipts=[];drained=[];already=[];fallback=[];failed=[]
    for file in files:
        ref=reference(file);row=json.loads(checked_path(ref).read_bytes())
        decision=row.get('decision');binding=row.get('binding_id')
        if (row.get('schema')!=1 or row.get('policy')!=cfg['policy']
                or not isinstance(binding,str) or not binding
                or not all(type(row.get(k))is int and row[k]>0 for k in ('issued_ns','deadline_ns','episode_deadline_ns'))
                or not row['issued_ns']<row['episode_deadline_ns']<=row['deadline_ns']
                or type(row.get('queries'))is not int or row['queries']<0
                or type(row.get('passed'))is not bool
                or type(row.get('wall_sec'))not in(int,float) or not math.isfinite(row['wall_sec']) or row['wall_sec']<0):
            raise ValueError('PREPARE actual invocation identity/deadline/report invalid')
        if row['passed'] is False:
            if not isinstance(row.get('failure'),str) or not row['failure']:
                raise ValueError('failed PREPARE invocation lost its original exception')
            failed.append(dict(record=ref,failure=row['failure'],decision=decision))
            receipts.append(dict(record=ref,binding_id=binding,passed=False,decision=decision))
            continue
        if row.get('failure') is not None or decision not in ('drained','already_delivered',
                'original_without_stationary_commit','original_without_delivery_lag_evidence'):
            raise ValueError('successful PREPARE invocation lacks a valid actual decision')
        state_owners={event.get('owner') for event in native
            if event.get('event')=='original_reference_state' and event.get('binding_id')==binding
            and event.get('phase')==prepared and event.get('gated') is True
            and event.get('pending_complete') is True and event.get('stationary') is True
            and event.get('evidence_valid') is True
            and row['issued_ns']<=event.get('source_ns',0)<min(row['deadline_ns'],row['episode_deadline_ns'])}
        if not {'/alicia_d_driver_node','/bessica_d_hw_interface'}<=state_owners:
            raise ValueError('successful PREPARE call lacks actual matching original dual PREPARED states')
        if decision in ('drained','already_delivered'):
            query=row.get('last_query')
            if (not isinstance(query,dict) or row['queries']<=0 or query.get('phase')!=legacy
                    or query.get('pending_complete') is not True or query.get('stationary') is not True
                    or not all(type(query.get(k))is int and query[k]>0 for k in (
                        'source_ns','sdk_stamp_ns','encoder_stamp_ns','controller_stamp_ns','commit_stamp_ns'))
                    or query['sdk_stamp_ns']!=query['commit_stamp_ns']
                    or not row['issued_ns']<=query['source_ns']<min(row['deadline_ns'],row['episode_deadline_ns'])
                    or any(not 0<=query['source_ns']-query[k]<=500_000_000
                        for k in ('sdk_stamp_ns','encoder_stamp_ns','controller_stamp_ns'))):
                raise ValueError('PREPARE actual delivery QUERY witness invalid')
            if decision=='drained':
                deadline=row.get('source_deadline_ns');start=row.get('wait_started')
                if (type(deadline)is not int or not query['source_ns']<deadline
                        or deadline>min(row['deadline_ns'],row['episode_deadline_ns'])
                        or not (isinstance(start,dict) or row.get('waited_for_inflight_write') is True)):
                    raise ValueError('PREPARE drain lacks bounded genuine wait witness')
                if start is not None:
                    if (start.get('pending_complete') is not False or start.get('phase')!=legacy
                            or type(start.get('source_ns'))is not int or type(start.get('sdk_stamp_ns'))is not int
                            or start.get('commit_stamp_ns')!=query['commit_stamp_ns']
                            or not 0<start['sdk_stamp_ns']<start['commit_stamp_ns']
                            or not row['issued_ns']<=start['source_ns']<=query['source_ns']
                            or not start['source_ns']<deadline<=start['source_ns']+100_000_000):
                        raise ValueError('PREPARE genuine delivery-lag start witness differs')
                drained.append(ref)
            else:
                if any(key in row for key in ('wait_started','source_deadline_ns','waited_for_inflight_write')):
                    raise ValueError('already-delivered decision includes an unreported drain')
                already.append(ref)
        else:
            fallback.append(ref)
        receipts.append(dict(record=ref,binding_id=binding,passed=True,decision=decision,
            original_prepared_state_owners=sorted(state_owners)))
    return dict(passed=not failed and bool(drained or already),configuration=configuration_ref,
        graph_pid=pid,actual_graph_import=audit_ref,native_original_events=native_ref,
        source_transition=transition,checks=prerequisites['prepare_delivery_checks'],
        receipts=receipts,drained=drained,already_delivered=already,original_fallback=fallback,failed=failed,
        actual_invocation_count=len(receipts),actual_delivery_guard_exercised=bool(drained or already),
        genuine_delivery_lag_repair_triggered=bool(drained),configured_only_is_not_acceptance=True,
        successful_original_prepare_corroborated_by_actual_dual_states=True,
        original_prepare_method_lexical_wrapper_verified=True,original_driver_prepare_retry_added=False,
        wait_wall_measurement_scope='report.wall_sec includes entire gateway prepare, not guard-only drain',
        drain_only_wall_elapsed_measured=False,scheduled_start_cap_enforced_by_verified_source=True,
        original_deadlines_extended=False,production_files_modified=False,physics_advanced_by_reviewer=0,
        real_time_performance_accepted=False,hardware_acceptance=False,
        historical_baseline_review=PREVIOUS_REVIEW_REF,immediate_failed_control_review=observed_ref)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case',required=True,choices=('B',))
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    configure_case(args.case)
    out = args.output.absolute() if args.output else REVIEW_OUTPUT
    if out != REVIEW_OUTPUT:
        raise ValueError('review output must be this exact predeclared case output')
    if out.parent != C or out.resolve() != out:
        raise ValueError('new direct campaign child output required')
    task = unit_info(TASK)
    if not inactive(task):
        raise RuntimeError('task must be inactive with MainPID=0; no services stopped')
    storage, binding = _storage(out, 'ssd'); out.mkdir(); (out/'snapshots').mkdir()
    result = dict(schema=1, at_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
        task_output=str(P), task_unit=task,case_id=CASE['case_id'],batch_plan=MASTER_REF,
        runtime_plan=reference(RUNTIME_PLAN),user_resume=reference(C/'resume_r1513/authorization.json'),
        timed_pause_request=verify_resume_request()['reference'],user_pause_deadline=USER_PAUSE_DEADLINE,
        acceptance_scope='independent supplemental-view to actual world bilateral loaded closure; no lift',
        simulation_phase_success=False, full_task_passed=False,
        full_autonomous_grasp_success=None, original_production_success_claimed=False,
        hardware_acceptance=False, real_time_performance_accepted=False,
        root_cause_confirmed=False, missing=[], parse_errors=[], evidence={}, checks={},
        reasons=[], classification='incomplete_independent_phase_evidence', storage_binding=binding)
    result['observer32_source_evidence']=verify_observer32_trial()
    result['withheld_B_control_history'] = verify_withheld_B_history(PREVIOUS_REVIEW_REF)
    result['reviewer_owner_path_publication']=dict(
        kind='withheld_B_untouched_observer32_source',original_frozen_reviewer=reference(
            REVIEWER.parent.parent/'observer32_full/review_observer32_full_r1656.py'),
        actual_publication_reviewer=reference(REVIEWER),immutable_master=MASTER_REF,
        case_reviewer_string=CASE['review_helper'],master_modified=False,
        original_frozen_reviewer_modified=False,original32_check_call_asts_unchanged=True)
    documents = {}; raw_files = {}

    def read(relative, *, json_data=True, required=False):
        if relative in raw_files:
            return documents.get(relative) if json_data else raw_files[relative]
        path = P/relative
        if not path.is_file():
            result['missing'].append(dict(path=relative, required=required))
            return None
        try:
            raw = path.read_bytes(); raw_files[relative] = raw
            target = out/'snapshots'/relative.replace('/', '__')
            with target.open('xb') as stream: stream.write(raw)
            assert target.read_bytes() == raw
            result['evidence'][relative] = dict(original_path=str(path),
                original_sha256=hashlib.sha256(raw).hexdigest(), bytes=len(raw),
                snapshot=reference(target), original_modified=False)
            if json_data:
                documents[relative] = json.loads(raw)
                return documents[relative]
            return raw
        except (OSError, ValueError, UnicodeDecodeError) as exc:
            result['parse_errors'].append(dict(path=relative, required=required, error=repr(exc)))
            return None

    def check(name, okay, reason):
        result['checks'][name] = bool(okay)
        if not okay: result['reasons'].append(reason)

    display_before = unit_info(DISPLAY)
    try:
        worker = read('worker_results.json', required=True)
        iso = read('isolation_result.json', required=True)
        read('stdout.log', json_data=False)
        graph = read('production_graph/results.json', required=True)
        parent = read('production_graph_process/parent_results.json')
        child = read('production_graph_process/child_results.json')
        sensor_child = read('sensor_process/child_results.json', required=True)
        sensor_parent = read('sensor_process/parent_results.json', required=True)
        sensor_runtime = read('sensor_process/runtime.json', required=True)
        sensor_configuration = read('sensor_process/configuration.json', required=True)
        sensor_request = read('sensor_process/seal_request.json', required=True)
        sensor_progress = read('sensor_process/finalization_progress.json', required=True)
        marker = read('stepping_finished.json', required=True)
        read('production_graph/original_attempt/results.json')
        for file in sorted((P/'production_graph_process').glob('timeout_*.capture.json')):
            read(str(file.relative_to(P)))
        audits = []
        for file in sorted(P.glob('imports.*.json')):
            audits.append(read(str(file.relative_to(P)), required=True))
        manifest = reference(MANIFEST) if MANIFEST.is_file() else None
        result['source_manifest'] = manifest
        isolation_ok = bool(isinstance(iso, dict) and iso.get('passed') is True
            and iso.get('returncode') == 0 and not iso.get('source_changed')
            and not iso.get('import_violations') and not iso.get('boundary_attempts')
            and iso.get('sandbox') and iso.get('seccomp') and audits
            and iso.get('imported_source_audits') == len(audits)
            and all(isinstance(a, dict) and a.get('complete') is True and not a.get('violations') for a in audits)
            and manifest and iso.get('source_manifest_sha256') == manifest['sha256'])
        check('complete_isolation_passed', isolation_ok, 'complete source/import/kernel isolation proof missing or not passed')

        # R5 admits a bounded functional transport contrast, never realtime acceptance.
        r5_errors = []; transport = dict(original_warm_budget_sec=2., selected_warm_budget_sec=30.,
            first_capture_budget_sec=120., socket_budget_sec=5., lifetime_sec=1800.,
            real_time_performance_accepted=False, render_over_original_2s=[], parent_over_original_2s=[])
        try:
            from simulation_validation.render_channel import load_session, require_qualified
            from simulation_validation.render_wire_v2 import capture_budget_sec, identity as frame_identity, validate_renderer
            session_path = RENDER/'session.json'; session = load_session(session_path)
            qualification = C/'render_activation_r1235/experiments/history/physics/history_results.json'
            kit_path = C/'windows_render_package_r1232/kit/render-kit.json'
            receipt_path = C/'windows_review_receipt_r1235/receipt.json'
            history_review_path = C/'render_activation_r1235/results.json'
            kit = json.loads(kit_path.read_bytes()); receipt = json.loads(receipt_path.read_bytes())
            history_review = json.loads(history_review_path.read_bytes())
            history = json.loads(qualification.read_bytes())
            registration_path = RENDER/'broker/worker_registration.json'
            registration = json.loads(registration_path.read_bytes())
            actual_config = read('configuration_criteria.json', required=True)
            actual_scene = read('scene/manifest.json', required=True)
            if (session.get('purpose') != 'complete_closure_task' or session.get('task_clock_mode') != 'physics'
                    or session.get('transport_policy') != R5_POLICY or capture_budget_sec(session, 1) != 30.
                    or session.get('physics_output') != str(P) or session.get('source_manifest') != manifest
                    or session.get('qualification') != reference(qualification)
                    or session.get('windows_local_review_receipt') != reference(receipt_path)
                    or session.get('worker_files') != kit['files'] or registration.get('files') != kit['files']
                    or registration.get('session_id') != session['session_id']
                    or receipt.get('reviewed') is not True or receipt.get('files') != kit['files']
                    or receipt.get('bundle_sha256') != kit['bundle_sha256']
                    or history_review.get('sensor_integrity_passed') is not True
                    or history_review.get('cleanup_complete') is not True or history_review.get('failure') is not None
                    or actual_config.get('render_session') != reference(session_path)
                    or actual_config.get('task_clock') != 'physics' or actual_config.get('virtual_execution') is not True
                    or actual_config.get('closure_phase_study') is not True
                    or not actual_config.get('closure_phase_qualification')
                    or sensor_configuration.get('render_session') != str(session_path)):
                raise ValueError('R5 session, actual task, installed files or fresh qualification binding differs')
            checked_path(receipt['document']); validate_renderer(registration['renderer'])
            require_qualified(session, actual_scene)
            transport['bindings'] = {name:reference(path) for name,path in (
                ('session',session_path),('kit',kit_path),('windows_receipt',receipt_path),
                ('qualification',qualification),('qualification_review',history_review_path),
                ('actual_registration',registration_path))}
            transport['historical_qualification'] = dict(frames=history['frames'],
                sensor_contract_passed=history['sensor_contract_passed'],
                warm_roundtrip_p95_sec=history['warm_roundtrip_p95_sec'],
                realtime_15hz_target_passed=history['realtime_15hz_target_passed'])
        except (OSError, KeyError, TypeError, ValueError, AttributeError) as exc:
            r5_errors.append(type(exc).__name__+': '+str(exc))
        check('r5_explicit_policy_and_fresh_qualification', not r5_errors,
            'R5 actual session/qualification binding unverified: '+'; '.join(r5_errors))

        timing_errors = []
        try:
            closed = read('render_channel/closed.json', required=True)
            raw = read('render_channel/events.jsonl', json_data=False, required=True)
            rows = [json.loads(line) for line in raw.splitlines() if line]
            if len(rows) > 6000: raise ValueError('render receipt count exceeds finite activation')
            for index,row in enumerate(rows):
                expected_budget = 120. if index == 0 else 30.
                elapsed = row.get('roundtrip_sec')
                if (row.get('frame_index') != index or type(elapsed) not in (int,float)
                        or not math.isfinite(elapsed) or not 0 <= elapsed < expected_budget
                        or row.get('selected_capture_wall_budget_sec') != expected_budget
                        or row.get('exceeds_original_warm_2s') is not (index > 0 and elapsed > 2.)
                        or row.get('time_source') != 'original_Ubuntu_capture_no_restamp'):
                    raise ValueError('render receipt order, selected deadline or original-overrun record differs')
                if index > 0 and elapsed > 2.:
                    transport['render_over_original_2s'].append(dict(frame_identity(row), roundtrip_sec=elapsed))
            parent_rows = sensor_parent.get('warm_capture_overrun_records')
            if not isinstance(parent_rows,list) or len(parent_rows) > 6000:
                raise ValueError('bounded parent capture overrun records required')
            seen = set()
            for row in parent_rows:
                index = row['frame_index']; began = row['capture_monotonic_ns']; completed = row['completed_monotonic_ns']
                if (type(index) is not int or not 0 < index < 6000 or index in seen
                        or not positive_int(began) or not positive_int(completed)
                        or not math.isclose(row['capture_wall_sec'], (completed-began)/1e9, rel_tol=0., abs_tol=1e-9)
                        or row['capture_wall_sec'] <= 2. or row.get('selected_budget_sec') != 30.
                        or row.get('accepted') is not (completed-began < 30_000_000_000)):
                    raise ValueError('parent original capture timing or acceptance differs')
                seen.add(index)
            transport['parent_over_original_2s'] = parent_rows
            retained = (worker or {}).get('rgbd_final_metrics', {})
            parent_metrics = retained.get('sensor_process', {})
            if (closed.get('transport_policy') != R5_POLICY or closed.get('frames') != len(rows)
                    or closed.get('warm_frames_over_original_2s') != len(transport['render_over_original_2s'])
                    or parent_metrics.get('transport_policy') != R5_POLICY
                    or parent_metrics.get('warm_capture_over_original_2s') != sum(r['accepted'] for r in parent_rows)):
                raise ValueError('actual renderer/parent metrics disagree with selected policy or overrun records')
            transport.update(render_metrics=closed, sensor_metrics=parent_metrics,
                accepted_render_frames=len(rows), original_2s_exceeded=bool(transport['render_over_original_2s'] or parent_rows),
                selected_30s_rejected_parent_frames=sum(not r['accepted'] for r in parent_rows),
                source_timestamps_rewritten=False, timing_is_actual_wall_not_source_time=True)
        except (OSError, KeyError, TypeError, ValueError, AttributeError) as exc:
            timing_errors.append(type(exc).__name__+': '+str(exc))
        transport.update(binding_errors=r5_errors, timing_evidence_errors=timing_errors)
        result['r5_transport_review'] = transport
        check('r5_capture_timing_evidence', not timing_errors,
            'R5 timing evidence incomplete: '+'; '.join(timing_errors))
        steps = worker.get('total_physical_steps') if isinstance(worker, dict) else None
        rounds = worker.get('rounds') if isinstance(worker, dict) else None
        round_zero = rounds[0] if isinstance(rounds, list) and rounds and isinstance(rounds[0], dict) else {}
        result.update(physical_steps=steps, simulation_time_sec=round_zero.get('metrics', {}).get('simulated_sec'),
            physics_wall_sec=worker.get('physics_wall_sec') if isinstance(worker, dict) else None,
            termination=round_zero.get('termination'),
            original_task_result=worker.get('original_task_result') if isinstance(worker, dict) else None,
            graph_failure=worker.get('production_graph_failure') if isinstance(worker, dict) else None,
            graph_parent_failure=parent.get('failure') if isinstance(parent, dict) else None,
            graph_child_failure=child.get('failure') if isinstance(child, dict) else None)
        result['first_failure_evidence'] = dict(physical_termination=result['termination'],
            graph_transport=result['graph_parent_failure'], graph_child=result['graph_child_failure'],
            note='preserve recorded boundaries; do not infer an unobserved root cause from timeout alone')
        check('actual_world_steps', positive_int(steps), 'positive actual world step count unavailable')

        # New post-COMMIT handoff remains separate from actual physical closure.
        post_errors=[];post_rows=[]
        prefix_post='production_graph/post_commit_stationary_candidate/'
        post_config=read(prefix_post+'configuration.json',required=True)
        post_derivation=read(prefix_post+'derivation.json',required=True)
        post_source=read(prefix_post+'isolated_reference_prepare.py',json_data=False,required=True)
        read(prefix_post+'post_commit_stationary.patch',json_data=False,required=True)
        for path in sorted((G/'post_commit_stationary_candidate').glob('*.json')):
            if len(path.stem)==6 and path.stem.isdecimal():
                post_rows.append(read(str(path.relative_to(P)),required=True))
        try:
            original=W/'src/alicia_flexible_grasp_supervisor/scripts/motion_gateway_node.py'
            adapter=W/'simulation_validation/post_commit_stationary_candidate.py'
            frozen=json.loads(MANIFEST.read_bytes())['canonical_source_sha256']
            if any(frozen.get(str(x))!=reference(x)['sha256'] for x in (original,adapter)):
                raise ValueError('post-COMMIT frozen original/adapter changed')
            if (post_config['policy']!='isolated_post_commit_original_stationary_v1'
                    or post_config['enabled'] is not True or post_config['default']!='off'
                    or post_config['scope']!=dict(qualified_phase=True,virtual_execution=True,task_clock='physics')
                    or post_config['source']!=reference(original) or post_config['adapter']!=reference(adapter)):
                raise ValueError('post-COMMIT candidate scope/source differs')
            for name in ('production_modified','production_class_modified','physical_parameters_changed',
                    'source_timestamps_changed','trajectory_start_changed','keepalive_changed','arm_predicates_changed','hardware_deployment_allowed'):
                if post_config.get(name) is not False:raise ValueError('post-COMMIT invariant '+name)
            raw=original.read_text();methods=[n for n in ast.walk(ast.parse(raw)) if isinstance(n,ast.FunctionDef) and n.name=='_prepare_physical_reference_lease']
            if len(methods)!=1:raise ValueError('prepare method not unique')
            n=methods[0];before=textwrap.dedent(''.join(raw.splitlines(True)[n.lineno-1:n.end_lineno]))
            old='        lease.commit()\n';extra='        _isolated_post_commit_stationary(self, lease)\n'
            if before.count(old)!=1 or post_source!=before.replace(old,old+extra).encode():
                raise ValueError('prepare derivative is not exact one-call insertion')
            if not post_rows or not all(isinstance(r,dict) and r.get('accepted') is True for r in post_rows):
                raise ValueError('post-COMMIT readiness not accepted in every actual invocation')
            for row in post_rows:
                for field in ('source_timestamps_changed','stationary_evidence_synthesized','keepalive_changed',
                        'trajectory_start_changed','lease_deadlines_changed','arm_predicates_changed','action_submitted','downstream_arm_retry'):
                    if row.get(field) is not False:raise ValueError('post-COMMIT call invariant '+field)
                receipts=row.get('last_receipts',[])
                if (len(receipts)!=2 or not row['boundary_source_ns']<row['accepted_source_ns']<row['fixed_trajectory_start_ns']
                        or not 0<=row['source_elapsed_sec']<row['effective_budget_sec']
                        or not all(r['stationary'] is True and r['pending_complete'] is True and r['post_commit_sdk'] is True
                            and row['boundary_source_ns']<r['sdk_ns']<=row['accepted_source_ns'] for r in receipts)):
                    raise ValueError('post-COMMIT actual paired receipt/boundary evidence differs')
        except (OSError,KeyError,TypeError,ValueError) as exc:post_errors.append(type(exc).__name__+': '+str(exc))
        result['post_commit_stationary_candidate']=dict(calls=len(post_rows),errors=post_errors,
            accepted_calls=sum(isinstance(r,dict) and r.get('accepted') is True for r in post_rows),
            snapshot_readiness_only=True,actual_ARM_and_motion_required_separately=True)
        check('post_commit_stationary_candidate',not post_errors,'post-COMMIT readiness/source proof missing or failed')

        # Candidate scheduling/evidence is a separate prerequisite. It never
        # substitutes for closed-plan, measured contact or no-lift proof below.
        baseline_errors=[];baseline_evidence={}
        graph_configuration=read('production_graph/configuration_criteria.json',required=True)
        try:
            baseline_evidence=verify_actual_production_candidate(read,actual_config,graph,graph_configuration,
                json.loads((LAUNCH_ROOT/'criteria.json').read_bytes()))
        except (KeyError,TypeError,ValueError,AttributeError,OSError) as exc:
            baseline_errors.append(type(exc).__name__+': '+str(exc))
        result['production_candidate_mapped_baseline']=dict(errors=baseline_errors,evidence=baseline_evidence,
            metadata_replaces_original_closed_plan_or_contacts=False)
        check('actual_production_candidate_mapped_baseline_exercised',not baseline_errors,
            'actual ordinary production mapped-baseline execution proof incomplete: '+'; '.join(baseline_errors))

        worker_sealed = bool(isinstance(worker, dict)
            and worker.get('finalization_complete') is True
            and worker.get('finalization_exit_code') == 0
            and worker.get('finalization_failures') == [])
        check('world_worker_finalization_complete', worker_sealed,
            'world worker finalization is missing, incomplete, or contains a component cleanup failure')
        sensor_errors = []; expected_seal = None
        try:
            from simulation_validation.sensor_finalization import (binding as seal_binding,
                FIELDS, SealingWatchdog, completed_child_metrics)
            if (not isinstance(worker, dict) or not isinstance(marker, dict)
                    or not isinstance(sensor_runtime, dict) or not isinstance(sensor_configuration, dict)
                    or not isinstance(sensor_parent, dict) or not isinstance(sensor_request, dict)
                    or not isinstance(sensor_child, dict) or not isinstance(sensor_progress, dict)):
                raise ValueError('required owned sensor sealing records are incomplete')
            run_id = worker.get('run_id'); pid = sensor_runtime.get('pid')
            expected_seal = seal_binding(P, run_id, pid)
            if (marker.get('real_steps') != steps or sensor_progress.get('phase') != 'completed'
                    or sensor_configuration.get('manifest', {}).get('run_id') != run_id
                    or sensor_parent.get('post_step_sealing_contract') != expected_seal
                    or any(sensor_request.get(k) != expected_seal[k] for k in FIELDS)
                    or any(sensor_progress.get(k) != expected_seal[k] for k in FIELDS)
                    or sensor_parent.get('finalization_progress') != sensor_progress):
                raise ValueError('sensor/marker/run/PID/fixed-step/source binding differs')
            # Review original completion clocks. The review's much later real
            # wall time must not invalidate a sealed historical completion.
            SealingWatchdog(expected_seal).check(sensor_progress,
                sensor_progress.get('observed_monotonic_ns'), steps)
            frames = sensor_request.get('frames')
            if (type(frames) is not int or frames <= 0 or sensor_parent.get('frames') != frames
                    or sensor_parent.get('returncode') != 0 or 'failure' not in sensor_parent
                    or sensor_parent['failure'] is not None or 'failure' not in sensor_child
                    or 'shutdown_error' not in sensor_parent or sensor_parent['shutdown_error'] is not None
                    or type(sensor_parent.get('physical_steps')) is not int
                    or sensor_parent['physical_steps'] != 0):
                raise ValueError('owned sensor parent is not cleanly drained')
            final_metrics = completed_child_metrics(sensor_child, sensor_progress, frames)
            retained = worker.get('rgbd_final_metrics')
            if (not isinstance(retained, dict) or retained.get('sensor_process', {}).get('pid') != pid
                    or retained.get('sensor_process', {}).get('frames') != frames
                    or retained.get('sensor_process', {}).get('failure') is not None
                    or retained.get('remote_render') != final_metrics.get('remote_render')):
                raise ValueError('worker final sensor metrics do not bind the owned durable child')
        except (KeyError, TypeError, ValueError, AttributeError, OSError, RuntimeError) as exc:
            sensor_errors.append(type(exc).__name__+': '+str(exc))
        result.update(sensor_sealing_binding=expected_seal, sensor_sealing_errors=sensor_errors,
            sensor_no_progress_supervision='original parent and outer bounded watchdog; completed-work clocks retained, no review-time renewal')
        check('owned_sensor_durable_completion', not sensor_errors,
            'owned sensor durable completion unverified: '+'; '.join(sensor_errors))

        event_bytes = read('production_graph/virtual_execution/events.jsonl', json_data=False, required=True)
        events = []
        if event_bytes is not None:
            try: events = [json.loads(line) for line in event_bytes.splitlines() if line]
            except (ValueError, UnicodeDecodeError) as exc:
                result['parse_errors'].append(dict(path='virtual_execution/events.jsonl', required=True, error=repr(exc)))
        accepted = [x for x in events if x.get('event') == 'action_accepted']
        terminals = [x for x in events if x.get('event') == 'action_terminal']
        actions = []; action_errors = []
        counts = collections.Counter(x.get('goal_id') for x in accepted)
        for action in accepted:
            goal = action.get('goal_id'); matches = [t for t in terminals if t.get('goal_id') == goal]
            end = matches[0] if len(matches) == 1 else None
            okay = bool(isinstance(goal, str) and goal and counts[goal] == 1 and end
                and end.get('state') == 3 and end.get('error_code') == 0
                and positive_int(action.get('start_ns')) and positive_int(end.get('source_ns'))
                and end['source_ns'] >= action['start_ns']
                and positive_int(end.get('actual_mj_step_count'))
                and positive_int(end.get('actual_feedback_stamp_ns'))
                and end['actual_feedback_stamp_ns'] <= end['source_ns'])
            actions.append(dict(goal_id=goal, accepted=action, terminal=end, verified=okay))
            if not okay: action_errors.append(dict(goal_id=goal, terminal_count=len(matches)))
        barrier_configuration = read('production_graph/virtual_execution/configuration.json', required=True)
        barrier_summary = read('production_graph/virtual_execution/results.json', required=True)
        barrier_errors = []; barrier_intervals = []; active_barrier = None; last_suppressed = 0
        for event in events:
            kind = event.get('event')
            if kind not in ('reference_write_barrier_entered', 'reference_write_barrier_left'): continue
            try:
                if kind == 'reference_write_barrier_entered':
                    words = event.get('sdk_position_words')
                    if (active_barrier is not None or not positive_int(event.get('source_ns'))
                            or not positive_int(event.get('retained_write_stamp_ns'))
                            or not 0 <= event['source_ns']-event['retained_write_stamp_ns'] <= 500000000
                            or not isinstance(event.get('binding_id'), str) or not event['binding_id']
                            or event.get('phase') not in (1, 5)
                            or event.get('physical_command_unchanged') is not True
                            or event.get('source_cache_modified') is not False
                            or event.get('candidate_changes_production_scheduling') is not True
                            or not isinstance(words, list) or len(words) != 7
                            or any(type(word) is not int for word in words)
                            or any(not 0 <= word <= 4095 for word in words[:6])
                            or not 0 <= words[6] <= 1000):
                        raise ValueError('entry lacks a valid paired-gate, retained actual SDK word proof')
                    active_barrier = dict(entered=event, baseline_ctrl=None, checked_actual_steps=0)
                else:
                    count = event.get('optional_commits_suppressed')
                    if (active_barrier is None or not positive_int(event.get('source_ns'))
                            or event['source_ns'] < active_barrier['entered']['source_ns']
                            or event.get('retained_write_stamp_ns') != active_barrier['entered']['retained_write_stamp_ns']
                            or type(count) is not int or count < last_suppressed):
                        raise ValueError('exit lacks the same retained actual write or monotonic suppression count')
                    active_barrier.update(left=event, actual_hold_verified=False)
                    barrier_intervals.append(active_barrier); active_barrier = None; last_suppressed = count
            except (KeyError, TypeError, ValueError) as exc:
                barrier_errors.append(str(exc))
        if active_barrier is not None: barrier_errors.append('paired candidate gate remains entered without a retained exit')
        status = barrier_summary.get('status', {}) if isinstance(barrier_summary, dict) else {}
        if (not isinstance(barrier_configuration, dict)
                or barrier_configuration.get('reference_write_barrier_candidate') is not True
                or status.get('reference_write_barrier_candidate') is not True
                or not barrier_intervals or last_suppressed <= 0
                or status.get('optional_same_word_commits_suppressed') != last_suppressed):
            barrier_errors.append('candidate was not enabled and actually exercised with complete entry/exit accounting')
        result.update(reference_write_barrier_intervals=barrier_intervals,
            candidate_evidence_replaces_original_release_checks=False)
        result.update(actions=actions, action_errors=action_errors, actual_task_motion_started=bool(accepted))
        check('actual_actions_confirmed', bool(actions) and all(a['verified'] for a in actions),
            'accepted actions lack unique successful measured terminals or valid source-time order')

        chain = []
        for file in sorted((G/'closure_phase').glob('chain_*.json')):
            row = read(str(file.relative_to(P)), required=True)
            if isinstance(row, dict): chain.append(row)
        arrivals = [x for x in chain if x.get('event') == 'original_observation_endpoint_check' and x.get('passed') is True]
        views = []
        for view in chain:
            if (view.get('event') != 'reached_view_rgbd_resolved' or view.get('resolved') is not True
                    or not positive_int(view.get('source_frame_stamp_ns'))
                    or view.get('source_frame_stamp_ns') != view.get('reference_source_stamp_ns')): continue
            for arrival in arrivals:
                stamp = arrival.get('source_stamp_ns'); delivered = view.get('source_stamp_ns')
                if not positive_int(stamp) or not positive_int(delivered) or stamp > delivered: continue
                eligible = [a['terminal'] for a in actions if a['verified'] and a['terminal']['source_ns'] <= stamp]
                if not eligible: continue
                latest = max(t['source_ns'] for t in eligible)
                if latest < view['source_frame_stamp_ns'] <= delivered:
                    views.append(dict(arrival=arrival, view=view, latest_successful_endpoint_ns=latest)); break
        result.update(chain=chain, original_observation_endpoint_passed=bool(arrivals), fresh_views=views)
        check('actual_arrival_and_new_rgbd', bool(views), 'no reached RGB-D capture later than the relevant actual successful endpoint')

        endpoint = read('production_graph/closure_phase/endpoint_request.json', required=True)
        closed_wire = read('production_graph/closure_phase/closed_plan.bin', json_data=False, required=True)
        closed_wire_ref = dict(path=str(G/'closure_phase/closed_plan.bin'),
            sha256=hashlib.sha256(closed_wire).hexdigest()) if closed_wire is not None else None
        check('closed_plan_wire_integrity', bool(isinstance(endpoint, dict) and closed_wire_ref
            and endpoint.get('plan_wire') == closed_wire_ref),
            'closed plan serialized bytes missing or differ from the endpoint reference')
        audit_rows = []
        for relative in ('production_graph/planning_audit.json', 'production_graph/planning_audit.json.execution'):
            row = read(relative)
            if isinstance(row, dict): audit_rows.append((relative, row))
        matches = [(name, row) for name, row in audit_rows if isinstance(endpoint, dict)
            and row.get('plan_id') == endpoint.get('plan_id')]
        audit_name, audit = matches[0] if matches else (None, {})
        surface = audit.get('multiview_surface', {}); metadata = audit.get('observe_return', {})
        registration = surface.get('latest_registration', {}) if isinstance(surface, dict) else {}
        binding_errors = []
        try:
            if not isinstance(endpoint, dict) or not endpoint.get('plan_id') or not matches:
                raise ValueError('closed plan lacks matching retained planning audit')
            if (audit.get('execution_strategy') != 'observe_return'
                    or audit.get('observation_motion_performed') is not True
                    or metadata.get('phase') != 'observation_contact' or surface.get('active') is not True):
                raise ValueError('matching plan does not record supplemental contact replanning')
            if (not endpoint.get('target_track_id')
                    or endpoint['target_track_id'] != metadata.get('target_track_id')
                    or endpoint['target_track_id'] != surface.get('target_track_id')
                    or not positive_int(audit.get('target_epoch'))
                    or audit.get('target_epoch') != metadata.get('target_epoch')
                    or audit.get('target_epoch') != surface.get('target_epoch')):
                raise ValueError('closed plan, registered surface and observation target identity differ')
            reached = metadata['reached_view']; fused = metadata['fused_source_stamps_ns']
            if (not isinstance(fused, list) or len(fused) < 2 or any(not positive_int(ns) for ns in fused)
                    or fused != surface.get('source_stamps_ns')
                    or not positive_int(surface.get('phase_id')) or not positive_int(reached.get('phase_id'))
                    or surface.get('phase_id') != reached.get('registration_phase_id')
                    or metadata.get('initial_surface_stamp_ns') not in fused
                    or reached.get('source_stamp_ns') not in fused
                    or audit.get('snapshot_stamp_ns') not in fused
                    or registration.get('ok') is not True
                    or registration.get('source_stamp_ns') != audit.get('snapshot_stamp_ns')):
                raise ValueError('same-source multiview registration/replanning binding incomplete')
            if not any(v['arrival'].get('plan_id') == metadata.get('view_plan_id')
                    and v['view'].get('phase_id') == reached.get('phase_id')
                    and v['view'].get('source_frame_stamp_ns') == reached.get('source_stamp_ns') for v in views):
                raise ValueError('registered reached view lacks this observation plan actual arrival/new RGB-D pair')
            # Planning-phase deadlines are intentionally NOT tested against the
            # final closure time. The original planner already admitted them.
            if type(endpoint.get('fused_view_count')) is not int or endpoint['fused_view_count'] < 2:
                raise ValueError('closed plan lacks multiple measured views')
        except (KeyError, TypeError, ValueError, AttributeError) as exc:
            binding_errors.append(str(exc))
        result.update(closure_endpoint=endpoint, planning_audit_path=audit_name,
            registration=registration, chain_binding_errors=binding_errors)
        check('same_plan_registered_replanning_chain', not binding_errors,
            'same-plan/target/view binding incomplete: '+'; '.join(binding_errors))

        world = read('round_00/closure_measurement.json', required=True)
        world_errors = []
        try:
            if (not isinstance(world, dict) or world.get('kind') != 'independent_world_closure_measurement'
                    or world.get('closure_component_verified') is not True
                    or world.get('checked_steps') != steps or not positive_int(world.get('closing_steps'))
                    or result['termination'] != 'SIMULATION_CLOSURE_ENDPOINT_REQUESTED'):
                raise ValueError('actual owner checked-step/closing/contact boundary incomplete')
            if not isinstance(endpoint, dict): raise ValueError('closure endpoint absent')
            ep_evidence = result['evidence']['production_graph/closure_phase/endpoint_request.json']
            if world.get('endpoint_request') != dict(path=ep_evidence['original_path'], sha256=ep_evidence['original_sha256']):
                raise ValueError('world result is not bound to this exact endpoint request')
            from simulation_validation.closure_phase import loaded_opposed_contact
            loaded_opposed_contact(world['final_contact'])
        except (KeyError, TypeError, ValueError, AttributeError) as exc:
            world_errors.append(str(exc))
        result.update(world_closure=world, world_closure_errors=world_errors,
            prediction_results_used_as_world_evidence=False)
        check('actual_world_loaded_closure', not world_errors,
            'world bilateral loaded closure unverified: '+'; '.join(world_errors))

        gripper_handoff_errors=[];gripper_handoff={};gripper_first_step=None;gripper_baseline=None
        gripper_commands=[row for row in events if row.get('event')=='actual_gripper_target_received']
        mapped_successes=[a for a in actions[3:] if a['verified']]
        terminal_before_gripper=None;gripper_command=None;release_coordinate=None;step_ns=None
        try:
            if len(mapped_successes)<2:raise ValueError('actual mapped pregrasp and descent terminals required')
            terminal_before_gripper=mapped_successes[-1]['terminal']
            matches=[e for e in gripper_commands if e['source_ns']>terminal_before_gripper['source_ns']]
            if not matches:raise ValueError('no actual original gripper target after descent terminal')
            gripper_command=min(matches,key=lambda e:e['source_ns'])
            duration=gripper_command['duration_sec'];gap=gripper_command['target_gap_m']
            if (type(duration) not in (int,float) or not math.isfinite(duration) or not 0.<duration<=10.
                    or type(gap) not in (int,float) or not math.isfinite(gap) or not 0.<=gap<=.05):
                raise ValueError('actual bounded gripper raw target is invalid')
            releases=[e for e in events if e.get('event')=='original_gated_coordinate_hold'
                and e.get('phase')==5 and terminal_before_gripper['source_ns']<e['source_ns']<gripper_command['source_ns']]
            if not releases:raise ValueError('descent release coordinate hold before gripper absent')
            release_coordinate=max(releases,key=lambda e:e['source_ns'])
            coordinate_duration=release_coordinate.get('duration_sec')
            if (type(coordinate_duration) not in (int,float) or not math.isfinite(coordinate_duration)
                    or coordinate_duration<=0.):
                raise ValueError('original release coordinate duration invalid')
            timestep=barrier_configuration.get('timestep_sec')
            if type(timestep) not in (int,float) or not math.isfinite(timestep) or timestep<=0.:
                raise ValueError('original virtual controller timestep missing')
            step_ns=round(timestep*1e9)
            if not positive_int(step_ns):raise ValueError('original virtual controller timestep invalid')
            command_types,_=original_message_decoders()
            retained_packets=[]
            for number,publication in enumerate((graph or {}).get('publications',[])):
                if (publication.get('topic')!='/joint_commands' or publication.get('publisher')!='/motion_gateway'
                        or publication.get('type')!='sensor_msgs/JointState'
                        or not terminal_before_gripper['source_ns']<publication.get('delivery_ns',0)<=gripper_command['source_ns']):
                    continue
                raw=bytes.fromhex(publication['bytes'])
                if len(raw)!=publication['payload_bytes'] or hashlib.sha256(raw).hexdigest()!=publication['payload_sha256']:
                    raise ValueError('retained original gripper packet bytes changed')
                message=decode_original_message('joint',raw,command_types)
                if (message.header.frame_id!='motion_gateway'
                        or list(message.name)!=['Joint%d'%i for i in range(1,7)]+['right_finger']
                        or len(message.position)!=7 or message.position[-1]!=gripper_command['target_gap_m']):
                    continue
                if (not 0<message.header.stamp.to_nsec()<=publication['delivery_ns']
                        or any(not math.isfinite(v) for v in message.position)):
                    raise ValueError('retained original gripper packet source/values invalid')
                retained_packets.append(dict(publication_index=number,payload_sha256=publication['payload_sha256'],
                    stamp_ns=message.header.stamp.to_nsec(),publication_ns=publication['delivery_ns'],
                    names=list(message.name),position=list(message.position)))
            gripper_handoff.update(original_gripper_packet_retained=bool(retained_packets),retained_packets=retained_packets,
                raw_packet_coverage='bounded2048 publication ring; absent packet is explicitly incomplete raw coverage, not fabricated')
        except (KeyError,TypeError,ValueError,AttributeError,ImportError,struct.error) as exc:
            gripper_handoff_errors.append(type(exc).__name__+': '+str(exc))

        finger_policy_errors=[];finger_policy_evidence={};finger_lineage={};finger_audit=None
        try:
            audit_execution=read('production_graph/virtual_execution/configuration.json',required=True)
            finger_audit=FingerTraceAudit(audit_execution['timestep_sec'])
        except (OSError,KeyError,TypeError,ValueError,AttributeError) as exc:
            finger_policy_errors.append(type(exc).__name__+': '+str(exc))
        terminal_first=read('production_graph/closure_endpoint_handoff/first_owner_observation.json',required=True)
        terminal_done=read('production_graph/closure_endpoint_handoff/completed.json',required=True)
        terminal_window=[]
        phases = collections.Counter(); trace_rows = 0; trace_error = None
        trace = P/'round_00/trajectory.jsonl'
        previous_sim_sec = 0.; previous_ctrl = None; barrier_index = 0
        sensor_epoch = sensor_configuration.get('epoch_ns') if isinstance(sensor_configuration, dict) else None
        if trace.is_file():
            try:
                if not positive_int(sensor_epoch): raise ValueError('sensor source epoch unavailable for actual command hold audit')
                with trace.open('rb') as stream:
                    for line in stream:
                        if not line.strip(): continue
                        row = json.loads(line); trace_rows += 1
                        if (isinstance(terminal_first,dict) and isinstance(terminal_done,dict)
                                and terminal_first.get('real_steps',-1)<=row.get('real_mj_step_calls',-2)<=terminal_done.get('last_real_steps',-3)):
                            if len(terminal_window)>=11:raise ValueError('terminal raw physical window exceeds11anchor/hold rows')
                            terminal_window.append(dict(row))
                        if finger_audit is not None:finger_audit.observe(row)
                        phases[str(row.get('phase', 'unknown'))] += 1
                        sim_sec = row.get('simulation_time_sec'); ctrl = row.get('measurement', {}).get('ctrl')
                        if (type(sim_sec) not in (int,float) or not math.isfinite(sim_sec)
                                or sim_sec <= previous_sim_sec or row.get('run_id') != (worker or {}).get('run_id')):
                            raise ValueError('actual trajectory time/run binding is invalid')
                        command_source = sensor_epoch+round(previous_sim_sec*1e9)
                        while (barrier_index < len(barrier_intervals)
                                and command_source >= barrier_intervals[barrier_index]['left']['source_ns']):
                            barrier_index += 1
                        if barrier_index < len(barrier_intervals):
                            interval = barrier_intervals[barrier_index]
                            if interval['entered']['source_ns'] <= command_source < interval['left']['source_ns']:
                                if (not isinstance(ctrl, list) or len(ctrl) != 8
                                        or any(type(v) not in (int,float) or not math.isfinite(v) for v in ctrl)):
                                    raise ValueError('candidate held command lacks all actual actuator controls')
                                if interval['baseline_ctrl'] is None:
                                    if previous_ctrl is None or previous_ctrl != ctrl:
                                        raise ValueError('candidate entry changed a real actuator command')
                                    interval['baseline_ctrl'] = list(ctrl)
                                if ctrl != interval['baseline_ctrl']:
                                    raise ValueError('an arm or gripper actuator command changed while paired candidate gate held')
                                interval['checked_actual_steps'] += 1
                        if (not gripper_handoff_errors and gripper_first_step is None
                                and command_source>=gripper_command['source_ns']+step_ns):
                            if gripper_baseline is None:
                                if not isinstance(previous_ctrl,list) or len(previous_ctrl)!=8:
                                    raise ValueError('gripper handoff lacks prior actual owner control')
                                gripper_baseline=list(previous_ctrl)
                            if (not isinstance(ctrl,list) or len(ctrl)!=8
                                    or any(type(v) not in (int,float) or not math.isfinite(v) for v in ctrl)):
                                raise ValueError('gripper handoff lacks finite current actual owner control')
                            if ctrl[6:]!=gripper_baseline[6:]:
                                arm_elapsed=(command_source-release_coordinate['source_ns']-step_ns)/1e9
                                finger_elapsed=(command_source-gripper_command['source_ns']-step_ns)/1e9
                                if (ctrl[:6]!=gripper_baseline[:6] or arm_elapsed<release_coordinate['duration_sec']
                                        or finger_elapsed<0. or finger_elapsed>gripper_command['duration_sec']):
                                    raise ValueError('actual gripper handoff changed retained arm or opened premature coordinate')
                                gripper_first_step=dict(real_mj_step_calls=row['real_mj_step_calls'],
                                    source_ns=command_source,ctrl=list(ctrl),previous_ctrl=gripper_baseline,
                                    arm_coordinate_elapsed_sec=arm_elapsed,gripper_elapsed_sec=finger_elapsed,
                                    arm_coordinate_duration_sec=release_coordinate['duration_sec'])
                        previous_sim_sec = sim_sec; previous_ctrl = ctrl
                result['trajectory'] = reference(trace)
            except (OSError, ValueError, UnicodeDecodeError) as exc: trace_error = repr(exc)
        else: trace_error = 'actual world trajectory absent'
        result.update(phase_counts=dict(phases), trajectory_rows=trace_rows, trajectory_error=trace_error)
        if gripper_first_step is None:
            gripper_handoff_errors.append('no actual post-descent gripper actuator change observed')
        gripper_handoff.update(accepted_gripper_command_events=gripper_commands,preceding_descent_terminal=terminal_before_gripper,
            release_coordinate=release_coordinate,first_actual_gripper_step=gripper_first_step,
            errors=gripper_handoff_errors,component_passed=not gripper_handoff_errors and trace_error is None,
            scope='validated command events and first actual owner actuator change; retained raw packets verified separately; not loaded-contact success')
        result['gripper_control_handoff']=gripper_handoff
        check('actual_gripper_clock_handoff',not gripper_handoff_errors and trace_error is None,
            'gripper command-event/independent coordinate-clock owner handoff incomplete: '+'; '.join(gripper_handoff_errors))
        for interval in barrier_intervals:
            interval['actual_hold_verified'] = (interval['checked_actual_steps'] > 0 and trace_error is None
                and positive_int(sensor_epoch) and interval['left']['source_ns'] <= sensor_epoch+round(previous_sim_sec*1e9))
        if not barrier_intervals or not all(v['actual_hold_verified'] for v in barrier_intervals):
            barrier_errors.append('actual owner trajectory does not verify every entered/exited candidate hold')
        result['reference_write_barrier_errors'] = barrier_errors
        check('paired_reference_write_barrier_exercised', not barrier_errors,
            'isolated candidate execution evidence incomplete: '+'; '.join(barrier_errors))
        no_lift = bool(not trace_error and trace_rows == steps and not phases.get('LIFT_OBJECT')
            and not phases.get('unknown')
            and isinstance(world, dict) and world.get('lift_tested') is False and world.get('lift_success') is None
            and isinstance(endpoint, dict) and endpoint.get('lift_tested') is False and endpoint.get('lift_success') is None
            and endpoint.get('original_production_success') is False and endpoint.get('real_tactile_claim') is False
            and endpoint.get('original_task_terminal_state') == 'HOLDING'
            and endpoint.get('full_task_success') is None)
        result.update(lift_tested=False if no_lift else None, lift_success=None,
            closure_completed=not world_errors)
        check('no_lift_actual_owner_boundary', no_lift, 'no-lift owner/endpoint/trajectory evidence incomplete')
        graph_ok = bool(isinstance(graph, dict) and not graph.get('background_failures')
            and not result['graph_failure'] and not result['graph_parent_failure']
            and not result['graph_child_failure'])
        check('graph_completed_without_transport_failure', graph_ok, 'graph final result absent or an original graph/transport failure remains')

        clock_errors=[]
        try:
            clock_plan_ref=reference(C/'gripper_clock_plan_r1247/criteria.json')
            axis_plan_ref=reference(C/'gripper_clock_plan_r1247/axis_handoff/criteria.json')
            clock_checks_ref=reference(C/'gripper_clock_checks_r1248/results.json')
            clock_plan=json.loads(checked_path(clock_plan_ref).read_bytes())
            axis_plan=json.loads(checked_path(axis_plan_ref).read_bytes())
            clock_checks=json.loads(checked_path(clock_checks_ref).read_bytes())
            launch=json.loads((LAUNCH_ROOT/'criteria.json').read_bytes())
            old_source_ref=reference(C/'source_manifest_r1231.json')
            old_sources=json.loads(checked_path(old_source_ref).read_bytes())['canonical_source_sha256']
            current_sources=json.loads(GRIPPER_SOURCE.read_bytes())['canonical_source_sha256']
            current_execution=(W/'simulation_validation/virtual_execution.py').read_text()
            previous_execution=checked_path(clock_plan['original_source']).read_text()
            coordinate_path=W/'simulation_validation/gated_reference_coordinate.py'
            current_coordinate=coordinate_path.read_text()
            previous_coordinate=checked_path(axis_plan['old_source']).read_text()
            def outside_step(text):
                tree=ast.parse(text)
                klass=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='GatedReferenceCoordinate')
                klass.body=[n for n in klass.body if not isinstance(n,ast.FunctionDef) or n.name!='check_step']
                return ast.dump(tree)
            expected_changed={str(W/'simulation_validation'/n) for n in ('virtual_execution.py','gated_reference_coordinate.py')}
            expected_added={str(W/'simulation_validation'/'test_gated_gripper_handoff.py')}
            if (clock_checks.get('all_passed') is not True or clock_checks.get('source_manifest')!=reference(GRIPPER_SOURCE)
                    or clock_checks.get('plan')!=clock_plan_ref or clock_checks.get('exact_collected_test_coverage') is not True
                    or clock_checks.get('expected_total_cases')!=clock_checks.get('total_cases')
                    or not positive_int(clock_checks.get('total_cases'))
                    or clock_checks.get('physical_task_entries')!=0
                    or clock_checks.get('simulation_phase_success') is not False
                    or set(clock_checks.get('changed_sources',[]))!=expected_changed
                    or set(clock_checks.get('added_sources',[]))!=expected_added
                    or clock_plan.get('source_manifest')!=old_source_ref or axis_plan.get('parent')!=clock_plan_ref
                    or clock_plan['original_source']['sha256']!=old_sources[str(W/'simulation_validation/virtual_execution.py')]
                    or axis_plan['old_source']['sha256']!=old_sources[str(coordinate_path)]
                    or current_execution.count('gripper_elapsed')!=4
                    or current_execution.replace('gripper_elapsed','elapsed')!=previous_execution
                    or outside_step(current_coordinate)!=outside_step(previous_coordinate)
                    or set(current_sources)-set(old_sources)!=expected_added
                    or {p for p in old_sources if old_sources[p]!=current_sources[p]}!=expected_changed
                    or launch.get('gripper_clock_plan')!=clock_plan_ref or launch.get('gripper_clock_checks')!=clock_checks_ref
                    or launch.get('gripper_axis_handoff_plan')!=axis_plan_ref):
                raise ValueError('declared clock/axis source correction or actual run binding differs')
        except (OSError,KeyError,TypeError,ValueError,AttributeError) as exc:
            clock_errors.append(type(exc).__name__+': '+str(exc))
        result['gripper_clock_source_correction']=dict(errors=clock_errors,source_bound=not clock_errors,
            actual_R1242_first_failure='local elapsed alias',axis_findings_scope='adjacent source-backed component control; not second observed R1242 failure',
            no_gates_removed=True,physical_success_inferred_from_tests=False,
            retained_gripper_source_manifest=reference(GRIPPER_SOURCE),current_runtime_source_manifest=manifest,
            retained_144_case_summary_rewritten=False)
        check('gripper_clock_correction_source_binding',not clock_errors,
            'gripper interpolation-clock source correction binding incomplete: '+'; '.join(clock_errors))

        # New R1288 prerequisites are independent of every physical predicate above.
        speed_errors = []; speed_parameters = {}; runtime_constraints = {}
        actual_config = read('configuration_criteria.json', required=True)
        graph_config = read('production_graph/configuration_criteria.json', required=True)
        execution_config = read('production_graph/virtual_execution/configuration.json', required=True)
        parameter_path = C/'simulation_speed_parameters_r1192/derived_parameters.json'
        try:
            parameter_ref = reference(parameter_path)
            document = json.loads(checked_path(parameter_ref).read_bytes())
            baseline_ref = reference(C/'measured_contact_policy_r370/derived_parameters.json')
            baseline = json.loads(checked_path(baseline_ref).read_bytes())['parameters']
            speed_parameters = document['parameters']
            changes = {'/robot/strict_execution_velocity_scaling': (.2, .4)}
            changes.update({('/robot/strict_execution_joint_velocity_limits_rad_s/'+name): (.02, .04)
                for name in ('Joint3', 'Joint4', 'Joint6')})
            changed = {key for key in set(baseline)|set(speed_parameters)
                if key not in baseline or key not in speed_parameters or baseline[key] != speed_parameters[key]}
            if (changed != set(changes) or any((baseline[key], speed_parameters[key]) != values
                    for key,values in changes.items())
                    or document['simulation_derivation']['policy'] != 'arm_main_speed_2x_v1'
                    or document['simulation_derivation']['baseline'] != baseline_ref
                    or document['simulation_derivation']['production_configuration_changed'] is not False):
                raise ValueError('speed record is not exactly the four declared parameter changes')
            if (actual_config.get('production_graph_config') != parameter_ref
                    or graph_config.get('parameter_record') != parameter_ref
                    or graph_config.get('graph_source_speed_profiles') is not True):
                raise ValueError('actual worker/graph parameter source or speed-profile binding differs')
            delta = graph_config['process_local_delta']
            if any(key == '/robot' or key.startswith('/robot/strict_execution')
                    or key == '/alicia_controller' or key.startswith('/alicia_controller/constraints')
                    for key in delta):
                raise ValueError('runtime delta overwrites frozen speed or controller constraint parameters')
            names = ['Joint%d'%i for i in range(1,7)]
            expected_limits = {name:min(speed_parameters['/robot/strict_execution_max_joint_velocity_rad_s'],
                speed_parameters.get('/robot/strict_execution_joint_velocity_limits_rad_s/'+name,
                    speed_parameters['/robot/strict_execution_max_joint_velocity_rad_s'])) for name in names}
            runtime_constraints = {name:{field:speed_parameters['/alicia_controller/constraints/'+name+'/'+field]
                for field in ('trajectory','goal')} for name in names}
            runtime_constraints.update({field:speed_parameters['/alicia_controller/constraints/'+field]
                for field in ('goal_time','stopped_velocity_tolerance')})
            if (execution_config.get('speed_limits_rad_s') != expected_limits
                    or execution_config.get('constraints') != runtime_constraints):
                raise ValueError('actual virtual executor speed limits or raw controller constraints differ')
            result['simulation_speed_parameters'] = dict(parameter_record=parameter_ref,
                baseline=baseline_ref, changed_parameters={key:dict(before=a,after=b) for key,(a,b) in changes.items()},
                all_other_parameters_unchanged=True, actual_speed_limits_rad_s=expected_limits,
                original_controller_speed=False, simulation_higher_limits=True,
                uniform_all_stage_speedup_claimed=False, measured_task_speedup=None)
        except (OSError,KeyError,TypeError,ValueError,AttributeError) as exc:
            speed_errors.append(type(exc).__name__+': '+str(exc))
        result['simulation_speed_parameter_errors'] = speed_errors
        check('actual_new_speed_parameter_binding', not speed_errors,
            'new speed source/runtime parameter binding incomplete: '+'; '.join(speed_errors))

        qualification_errors=[]
        try:
            result['speed_requalification']=verify_fresh_production_qualification(
                read,actual_config,graph_config,parameter_path)
        except (OSError,KeyError,TypeError,ValueError,AttributeError,ImportError) as exc:
            qualification_errors.append(type(exc).__name__+': '+str(exc))
        result['speed_requalification_errors']=qualification_errors
        check('retained_speed_qualification_actual_binding',not qualification_errors,
            'fresh candidate qualification/runtime binding incomplete: '+'; '.join(qualification_errors))

        tolerance_errors = []; tolerance_rows = []
        try:
            prefix = 'production_graph/contact_linear_tolerance_candidate/'
            cfg = read(prefix+'configuration.json', required=True)
            derivative = read(prefix+'isolated_contact_linear_action_goal.py', json_data=False, required=True)
            patch = read(prefix+'contact_linear_tolerance.patch', json_data=False, required=True)
            policy = 'isolated_contact_linear_native_path_intersection_v1'
            producer = W/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/contact_linear_reference.py'
            native = W/'src/real-arm/alicia_d_driver/include/alicia_d_driver/physical_reference_transport.hpp'
            adapter = W/'simulation_validation/contact_linear_tolerance_candidate.py'
            source_paths = (producer,native,producer.with_name('observation_tracking_contract.py'))
            frozen = json.loads(MANIFEST.read_bytes())['canonical_source_sha256']
            for path in (*source_paths,adapter):
                if frozen.get(str(path)) != reference(path)['sha256']: raise ValueError('tolerance frozen source changed')
            if (actual_config.get('contact_linear_tolerance_candidate') is not True
                    or graph_config.get('contact_linear_tolerance_candidate') is not True
                    or cfg.get('policy') != policy or cfg.get('enabled') is not True or cfg.get('default') != 'off'
                    or cfg.get('scope') != dict(qualified_phase=True,virtual_execution=True,task_clock='physics')
                    or cfg.get('sources') != [reference(path) for path in source_paths]
                    or cfg.get('adapter') != reference(adapter) or cfg.get('native_path_cap_rad') != .09):
                raise ValueError('tolerance activation/scope/source binding differs')
            for field in ('production_modified','physical_parameters_changed','native_receiver_modified',
                    'non_path_goal_fields_modified','trajectory_modified','source_timestamps_changed','hardware_deployment_allowed'):
                if cfg.get(field) is not False: raise ValueError('tolerance invariant '+field)
            raw = producer.read_text()
            nodes = [n for n in ast.parse(raw).body if isinstance(n,ast.FunctionDef) and n.name=='bound_contact_linear_action_goal']
            if len(nodes) != 1: raise ValueError('original tolerance producer not unique')
            node = nodes[0]; original = textwrap.dedent(''.join(raw.splitlines(True)[node.lineno-1:node.end_lineno]))
            old = "position=_positive(row.get('trajectory'),'PATH')"
            new = "position=min(_positive(row.get('trajectory'),'PATH'), 0.09)"
            expected = original.replace(old,new)
            if (original.count(old) != 1 or derivative != expected.encode()
                    or cfg.get('original_handler_sha256') != hashlib.sha256(original.encode()).hexdigest()
                    or cfg.get('derivative_handler_sha256') != hashlib.sha256(derivative).hexdigest()):
                raise ValueError('tolerance derivative is not exactly the reviewed single-expression intersection')
            expected_patch = ''.join(difflib.unified_diff(original.splitlines(True),expected.splitlines(True),
                fromfile='original_contact_linear_action_goal',tofile='isolated_contact_linear_action_goal')).encode()
            if patch != expected_patch: raise ValueError('tolerance derivative patch differs')
            for key,name in (('candidate','isolated_contact_linear_action_goal.py'),('patch','contact_linear_tolerance.patch')):
                if cfg[key] != reference(G/'contact_linear_tolerance_candidate'/name): raise ValueError('tolerance artifact reference differs')
            paths = sorted((G/'contact_linear_tolerance_candidate').glob('[0-9][0-9][0-9][0-9][0-9][0-9].json'))
            if not paths or [int(p.stem) for p in paths] != list(range(1,len(paths)+1)):
                raise ValueError('tolerance invocation sequence absent/incomplete; descent not established')
            for path in paths:
                row = read(str(path.relative_to(P)), required=True); tolerance_rows.append(row)
                configured = row['configured_path_position_tolerance_rad']; selected = row['selected_path_position_tolerance_rad']
                if (row.get('policy') != policy or row.get('accepted') is not True
                        or row.get('reference_domain') not in ('wire','physical')
                        or row.get('joint_names') != ['Joint%d'%i for i in range(1,7)]
                        or not isinstance(configured,list) or not isinstance(selected,list) or len(configured)!=6 or len(selected)!=6
                        or any(type(v) not in (int,float) or not math.isfinite(v) or v<=0 for v in configured+selected)
                        or configured != [runtime_constraints[n]['trajectory'] for n in row['joint_names']]
                        or selected != [min(v,.09) for v in configured]
                        or row.get('raw_controller_constraints_sha256') != digest(runtime_constraints)
                        or row.get('native_path_cap_rad') != .09 or row.get('native_source_sha256') != reference(native)['sha256']
                        or row.get('derivative_handler_sha256') != cfg['derivative_handler_sha256']
                        or any(row.get(k) is not False for k in ('raw_configuration_modified','original_audit_modified',
                            'trajectory_modified','source_timestamps_changed','execution_authorized','hardware_deployment_allowed'))):
                    raise ValueError('actual tolerance selected limits/raw snapshot/invariants differ')
                for field in ('trajectory_sha256','original_audit_sha256'):
                    value=row.get(field)
                    if not isinstance(value,str) or len(value)!=64 or any(c not in '0123456789abcdef' for c in value):
                        raise ValueError('tolerance call lacks original proof/trajectory identity')
            if {row['reference_domain'] for row in tolerance_rows} != {'wire','physical'}:
                raise ValueError('tolerance actual wire and physical calls not both retained')
        except (OSError,KeyError,TypeError,ValueError,AttributeError) as exc:
            tolerance_errors.append(type(exc).__name__+': '+str(exc))
        result['contact_linear_tolerance_candidate'] = dict(calls=len(tolerance_rows), errors=tolerance_errors,
            complete=not tolerance_errors, missing_calls_are_incomplete=True, actual_motion_required_separately=True)
        check('actual_contact_tolerance_intersection', not tolerance_errors,
            'tolerance candidate activation or invocation proof incomplete: '+'; '.join(tolerance_errors))

        # Capture-index recovery is an input contrast, never a view-admission gate.
        fault_errors = []; receipt_errors = []; fault_rows = []; fault_config = {}
        fault_report = dict(active_until_frame=450, previous_active_until_frame=900,
            schedule_depends_only_on_capture_index=True, restored_depth_is_qualification=False,
            original_new_view_qualification_required=True, full_task_success_from_recovery=False,
            unchanged_required_checks=['actual_arrival_and_new_rgbd',
                'same_plan_registered_replanning_chain', 'actual_actions_confirmed'])
        try:
            plan_path = C/'transient_depth_speed_plan_r1181/criteria.json'
            fault_path = C/'transient_depth_speed_plan_r1181/fault.json'
            old_path = C/'transient_depth_plan_r912/fault.json'
            checks_path = C/'transient_depth_checks_r1182/results.json'
            plan = json.loads(plan_path.read_bytes()); fault_ref = reference(fault_path)
            fault_config = json.loads(fault_path.read_bytes()); old = json.loads(old_path.read_bytes())
            changed = {k for k in set(old)|set(fault_config) if old.get(k) != fault_config.get(k)}
            checks = json.loads(checks_path.read_bytes())
            boundary = json.loads(checked_path(checks['boundary']).read_bytes())
            # The unchanged fault fixture was actually executed under R1170.
            # Prove precise reuse across the speed, ARM and QUIESCE changes;
            # do not relabel the old check as a current execution.
            fault_source_ref = reference(C/'source_manifest_r1170.json')
            old_sources = json.loads(checked_path(fault_source_ref).read_bytes())['canonical_source_sha256']
            frozen = json.loads(MANIFEST.read_bytes())['canonical_source_sha256']
            speed_only_sources = {str(W/'simulation_validation'/name) for name in (
                'simulation_parameter_record.py','main_motion_speed_diagnostic.py',
                'test_simulation_speed_record.py','test_main_motion_speed_diagnostic.py')}
            speed_sources=json.loads((C/'source_manifest_r1193.json').read_bytes())['canonical_source_sha256']
            arm_source_ref=reference(C/'source_manifest_r1207c.json')
            arm_sources=json.loads(checked_path(arm_source_ref).read_bytes())['canonical_source_sha256']
            expected_changed={str(W/'simulation_validation'/n) for n in ('virtual_execution.py','a_physics_run.py','a_physics_worker.py','production_sensor_graph.py')}
            expected_added={str(W/'simulation_validation'/n) for n in ('arm_write_barrier_candidate.py','arm_write_barrier_native_fixture.py','test_arm_write_barrier.py','test_arm_write_barrier_wiring.py','test_arm_write_barrier_additional.py')}
            candidate_checks=json.loads((C/'arm_write_barrier_checks_r1207c/results.json').read_bytes())
            quiesce_changed={str(W/'simulation_validation'/n) for n in ('a_physics_run.py','a_physics_worker.py','production_sensor_graph.py')}
            quiesce_added={str(W/'simulation_validation'/n) for n in ('quiesce_idle_drain_candidate.py','quiesce_idle_drain_native_fixture.py','test_quiesce_idle_drain.py','test_quiesce_idle_drain_wiring.py')}
            quiesce_checks=json.loads((C/'quiesce_idle_drain_checks_r1219b/results.json').read_bytes())
            quiesce_source_ref=reference(C/'source_manifest_r1219.json')
            quiesce_sources=json.loads(checked_path(quiesce_source_ref).read_bytes())['canonical_source_sha256']
            render_changed={str(W/'simulation_validation'/n) for n in ('render_wire_v2.py','render_broker.py')}
            render_added={str(W/'simulation_validation'/n) for n in ('test_render_functional_30s.py','test_render_30s_connection.py')}
            render_checks=json.loads((C/'render_functional_checks_r1231/results.json').read_bytes())
            render_source_ref=reference(C/'source_manifest_r1231.json')
            render_sources=json.loads(checked_path(render_source_ref).read_bytes())['canonical_source_sha256']
            gripper_changed={str(W/'simulation_validation'/n) for n in ('virtual_execution.py','gated_reference_coordinate.py')}
            gripper_added={str(W/'simulation_validation'/'test_gated_gripper_handoff.py')}
            gripper_checks=json.loads((C/'gripper_clock_checks_r1248/results.json').read_bytes())
            gripper_sources=json.loads(GRIPPER_SOURCE.read_bytes())['canonical_source_sha256']
            if (set(old_sources)!=set(speed_sources)
                    or {p for p in old_sources if old_sources[p]!=speed_sources[p]}!=speed_only_sources
                    or not set(speed_sources)<=set(arm_sources)
                    or set(arm_sources)-set(speed_sources)!=expected_added
                    or {p for p in speed_sources if speed_sources[p]!=arm_sources[p]}!=expected_changed
                    or candidate_checks.get('all_passed') is not True
                    or candidate_checks.get('source_manifest')!=arm_source_ref
                    or set(candidate_checks.get('changed_sources',[]))!=expected_changed
                    or set(candidate_checks.get('added_sources',[]))!=expected_added
                    or not set(arm_sources)<=set(quiesce_sources)
                    or set(quiesce_sources)-set(arm_sources)!=quiesce_added
                    or {p for p in arm_sources if arm_sources[p]!=quiesce_sources[p]}!=quiesce_changed
                    or quiesce_checks.get('all_passed') is not True
                    or quiesce_checks.get('source_manifest')!=quiesce_source_ref
                    or set(quiesce_checks.get('changed_sources',[]))!=quiesce_changed
                    or set(quiesce_checks.get('added_sources',[]))!=quiesce_added
                    or not set(quiesce_sources)<=set(render_sources)
                    or set(render_sources)-set(quiesce_sources)!=render_added
                    or {p for p in quiesce_sources if quiesce_sources[p]!=render_sources[p]}!=render_changed
                    or render_checks.get('all_passed') is not True
                    or render_checks.get('source_manifest')!=render_source_ref
                    or set(render_checks.get('changed_sources',[]))!=render_changed
                    or set(render_checks.get('added_sources',[]))!=render_added
                    or not set(render_sources)<=set(gripper_sources)
                    or set(gripper_sources)-set(render_sources)!=gripper_added
                    or {p for p in render_sources if render_sources[p]!=gripper_sources[p]}!=gripper_changed
                    or gripper_checks.get('all_passed') is not True
                    or gripper_checks.get('source_manifest')!=reference(GRIPPER_SOURCE)
                    or set(gripper_checks.get('changed_sources',[]))!=gripper_changed
                    or set(gripper_checks.get('added_sources',[]))!=gripper_added):
                raise ValueError('declared speed/ARM/QUIESCE/render/gripper-clock source transitions differ')
            fault_import_audits = sorted(checked_path(checks['boundary']).parent.glob('imports.*.json'))
            if not fault_import_audits or len(fault_import_audits) != checks['isolation']['imported_source_audits']:
                raise ValueError('retained fault fixture import audits are incomplete')
            dependency_refs = {}
            for audit_path in fault_import_audits:
                audit = json.loads(audit_path.read_bytes())
                if audit.get('complete') is not True or audit.get('violations'):
                    raise ValueError('retained fault fixture import audit did not pass')
                for row in audit['sources']:
                    if row['category'] == 'project':
                        current = reference(row['path'])
                        if not old_sources.get(row['path']) == frozen.get(row['path']) == row['sha256'] == current['sha256']:
                            raise ValueError('retained fault fixture dependency changed: '+row['path'])
                        dependency_refs[row['path']] = current
            launch_path = LAUNCH_ROOT/'criteria.json'
            launch = json.loads(launch_path.read_bytes())
            render_session = json.loads((RENDER/'session.json').read_bytes())
            cfg = read('sensor_fault/configuration.json', required=True)
            implementation = reference(W/'simulation_validation/sensor_fault.py')
            expected_scene = CASE['scene_case']
            case_input_proof=verify_case_input_binding(read,actual_config,launch,render_session)
            if (set(old) != set(fault_config) or changed != {'active_until_frame'}
                    or type(old['active_until_frame']) is not int or old['active_until_frame'] != 900
                    or type(fault_config['active_until_frame']) is not int or fault_config['active_until_frame'] != 450
                    or plan.get('only_new_factor') != dict(field='active_until_frame',before=900,after=450)
                    or plan.get('previous_fault') != reference(old_path) or plan.get('fault') != fault_ref
                    or plan.get('source_manifest') != fault_source_ref or plan.get('camera_hz') != 15.
                    or plan.get('maximum_complete_task_entries') != 1 or plan.get('automatic_retry') is not False
                    or plan.get('schedule_depends_only_on_capture_index') is not True
                    or plan.get('algorithm_phase_or_object_truth_not_used') is not True
                    or launch.get('transient_depth_plan') != reference(plan_path)
                    or launch.get('transient_checks') != reference(checks_path)
                    or launch.get('fault_configuration') != fault_ref or launch.get('source_manifest') != manifest
                    or launch.get('scene_case') != expected_scene or render_session.get('scene_case') != expected_scene
                    or actual_config.get('sensor_fault') != fault_ref or actual_config.get('closure_sensor_stress') is not True
                    or actual_config.get('sensor_capture_hz') != 15. or sensor_configuration.get('sample_hz') != 15.
                    or sensor_configuration.get('sensor_fault') != fault_ref
                    or cfg.get('configuration_source') != fault_ref or cfg.get('configuration') != fault_config
                    or cfg.get('implementation') != implementation or cfg.get('timestamps_preserved') is not True
                    or cfg.get('original_stream') != '../public_sensor_stream'
                    or cfg.get('derived_stream') != '../derived_sensor_stream'):
                raise ValueError('fault contrast/source/actual configuration or first450 scene binding differs')
            if (frozen.get(implementation['path']) != implementation['sha256']
                    or checks.get('all_passed') is not True or checks.get('source_unchanged') is not True
                    or checks.get('physical_steps') != 0 or checks['isolation'].get('passed') is not True
                    or checks['isolation'].get('source_manifest_sha256') != fault_source_ref['sha256']
                    or boundary.get('all_passed') is not True or boundary.get('case_count') != 7
                    or [r['frame_index'] for r in boundary['cases']] != [0,299,300,449,450,759,849]
                    or boundary.get('algorithm_qualification_claim') is not False
                    or boundary.get('full_task_success') is not False):
                raise ValueError('source-bound seven-frame input contrast evidence incomplete')
            for metrics in (sensor_child['final_metrics'],worker['rgbd_final_metrics']):
                recorded = metrics['sensor_fault']
                if (recorded.get('configuration') != fault_config or recorded.get('calibrated') is not False
                        or recorded.get('object_truth_used') is not False):
                    raise ValueError('actual final sensor fault metrics differ')
            fault_report.update(plan=reference(plan_path),configuration=fault_ref,previous_configuration=reference(old_path),
                boundary_checks=reference(checks_path),launcher=reference(launch_path),scene_case=expected_scene,
                active_case_input_binding=case_input_proof,
                historical_fixture_source_manifest=fault_source_ref,current_source_manifest=manifest,
                historical_fixture_reexecuted=False,
                declared_source_changes=sorted(speed_only_sources|expected_changed|quiesce_changed|render_changed|gripper_changed),
                declared_source_additions=sorted(expected_added|quiesce_added|render_added|gripper_added|
                    {str(W/'simulation_validation'/name) for name in ('finger_response_diagnostic.py',
                    'closure_finger_tracking.py','test_closure_finger_tracking.py','test_closure_finger_hard_guards.py','finger_policy_controls.py')}),
                retained_arm_source_manifest=arm_source_ref,retained_quiesce_source_manifest=quiesce_source_ref,retained_render_source_manifest=render_source_ref,
                unchanged_fixture_dependencies=list(dependency_refs.values()),
                retained_fixture_import_audits=[reference(path) for path in fault_import_audits],
                only_configuration_change=sorted(changed))
        except (OSError,KeyError,TypeError,ValueError,AttributeError) as exc:
            fault_errors.append(type(exc).__name__+': '+str(exc))
        check('actual_transient_depth_single_factor_binding', not fault_errors,
            'transient depth configuration binding incomplete: '+'; '.join(fault_errors))
        try:
            raw = read('sensor_fault/events.jsonl', json_data=False, required=True)
            fault_rows = [json.loads(line) for line in raw.splitlines() if line]
            count = sensor_child['frames']; indexes = {}
            if type(count) is not int or not 450 < count <= 5402 or len(fault_rows) != count:
                raise ValueError('actual prefix and recovered suffix receipts absent/incomplete')
            for stream,metric in (('public_sensor_stream','sensor_stream'),('derived_sensor_stream','derived_sensor_stream')):
                raw = read(stream+'/frames.jsonl', json_data=False, required=True)
                indexes[stream] = [json.loads(line) for line in raw.splitlines() if line]
                final = sensor_child['final_metrics'][metric]
                if (len(indexes[stream]) != count or final.get('frames') != count or final.get('rejected_frames') != 0
                        or final.get('index') != reference(P/stream/'frames.jsonl')):
                    raise ValueError('original/derived source index or final count differs')
            if any(m['sensor_fault'].get('frames') != count for m in
                    (sensor_child['final_metrics'],worker['rgbd_final_metrics'])):
                raise ValueError('fault receipt count differs from actual final metrics')
            last_stamp = last_sim = None; changed_prefix = 0
            for i,row in enumerate(fault_rows):
                active = i < 450; metadata = []
                for stream,rows in indexes.items():
                    entry = rows[i]; packet = entry['packet']
                    expected_path = P/stream/('frame_%06d'%i)/'sensor.json'
                    if (type(entry.get('frame_index')) is not int or entry['frame_index'] != i
                            or entry.get('cycle') != 0 or entry.get('rejection') is not None
                            or packet.get('path') != str(expected_path)):
                        raise ValueError('source index frame/path/rejection differs at frame %d'%i)
                    meta = json.loads(checked_path(packet).read_bytes()); metadata.append(meta)
                    if entry.get('simulation_time_sec') != meta.get('simulation_time_sec'):
                        raise ValueError('index simulation time differs at frame %d'%i)
                original,derived = metadata
                same_meta = lambda m:{k:v for k,v in m.items() if k != 'arrays_sha256'}
                if (same_meta(original) != same_meta(derived) or original.get('run_id') != worker.get('run_id')
                        or row.get('run_id') != original['run_id'] or row.get('sequence') != original.get('sequence')
                        or row.get('source_stamp_ns') != original.get('stamp_ns')
                        or row.get('simulation_time_sec') != original.get('simulation_time_sec')
                        or not positive_int(row.get('source_stamp_ns'))
                        or (last_stamp is not None and (row['source_stamp_ns'] <= last_stamp or row['simulation_time_sec'] <= last_sim))
                        or type(row.get('frame_index')) is not int or row['frame_index'] != i
                        or type(row.get('active_until_frame')) is not int or row['active_until_frame'] != 450
                        or row.get('stress_active') is not active or row.get('seed') != fault_config['seed']
                        or any(row.get(k) != fault_config[k] for k in ('dropout_block_size_px','dropout_hold_frames'))
                        or row.get('calibration_claimed') is not False or row.get('object_truth_used') is not False):
                    raise ValueError('fault source identity/time/schedule differs at frame %d'%i)
                for key in ('original_depth_sha256','derived_depth_sha256'):
                    value = row.get(key)
                    if not isinstance(value,str) or len(value)!=64 or any(c not in '0123456789abcdef' for c in value):
                        raise ValueError('invalid depth digest at frame %d'%i)
                pixel_keys = ('original_valid_pixels','derived_valid_pixels','changed_pixels','injected_dropout_pixels')
                if (any(type(row.get(k)) is not int or row[k] < 0 for k in pixel_keys)
                        or row['changed_pixels'] != row['injected_dropout_pixels']
                        or row['derived_valid_pixels']+row['injected_dropout_pixels'] != row['original_valid_pixels']):
                    raise ValueError('dropout-only pixel accounting differs at frame %d'%i)
                if active:
                    if (row.get('random_stream') != 'SeedSequence([seed, physical_capture_frame_index])'
                            or row.get('dropout_random_stream') != 'SeedSequence([seed, 0xD0, physical_capture_frame_index // hold])'):
                        raise ValueError('active seeded schedule differs at frame %d'%i)
                    changed_prefix += int(row['changed_pixels'] > 0)
                elif (row['original_depth_sha256'] != row['derived_depth_sha256'] or row['changed_pixels'] != 0
                        or row.get('random_stream') != 'not sampled outside declared capture-frame window'
                        or row.get('dropout_random_stream') != 'inactive after declared capture-frame window'):
                    raise ValueError('recovered suffix is not unchanged original depth at frame %d'%i)
                last_stamp,last_sim = row['source_stamp_ns'],row['simulation_time_sec']
            if not changed_prefix: raise ValueError('initial stress was not actually exercised')
            fault_report.update(receipt_count=count,active_frames=450,inactive_frames=count-450,
                changed_prefix_frames=changed_prefix,boundary_receipts=fault_rows[449:451],
                source_metadata_preserved=True,inactive_receipts_equal_original_depth=True,
                pixel_arrays_recomputed_in_review=False)
        except (OSError,KeyError,TypeError,ValueError,AttributeError) as exc:
            receipt_errors.append(type(exc).__name__+': '+str(exc))
        fault_report.update(configuration_errors=fault_errors,receipt_errors=receipt_errors)
        result['transient_depth_capture_window'] = fault_report
        check('actual_transient_depth_receipts', not receipt_errors,
            'transient depth actual receipts incomplete: '+'; '.join(receipt_errors))
        arm_errors=[];arm_reports=[];suppressed_steps=set();arm_owner_evidence=None
        try:
            arm_plan_ref=reference(C/'arm_write_barrier_plan_r1206/criteria.json')
            arm_checks_ref=reference(C/'arm_write_barrier_checks_r1207c/results.json')
            arm_native_ref=reference(C/'arm_write_barrier_fixture_r1208/results.json')
            arm_checks=json.loads(checked_path(arm_checks_ref).read_bytes())
            arm_retained_ref=reference(C/'arm_write_barrier_checks_r1207/results.json')
            arm_retained=json.loads(checked_path(arm_retained_ref).read_bytes())
            arm_native=json.loads(checked_path(arm_native_ref).read_bytes())
            arm_launch=json.loads((LAUNCH_ROOT/'criteria.json').read_bytes())
            arm_source_ref=reference(C/'source_manifest_r1207c.json')
            if (arm_checks.get('all_passed') is not True or arm_checks.get('source_manifest')!=arm_source_ref
                    or arm_checks.get('retained_results')!=arm_retained_ref
                    or arm_retained.get('all_passed') is not True or arm_retained.get('plan')!=arm_plan_ref
                    or arm_checks.get('runtime_unchanged') is not True or arm_checks.get('total_cases')!=305
                    or arm_launch.get('arm_write_barrier_candidate') is not True
                    or arm_launch.get('arm_write_barrier_plan')!=arm_plan_ref
                    or arm_launch.get('arm_write_barrier_checks')!=arm_checks_ref
                    or arm_launch.get('arm_write_barrier_native_fixture')!=arm_native_ref
                    or arm_launch.get('source_manifest')!=manifest
                    or arm_launch.get('retained_arm_source_manifest')!=arm_source_ref
                    or arm_launch.get('retained_arm_summary_rewritten') is not False
                    or arm_native.get('kind')!='constructed_native_arm_handoff_fixture_summary'
                    or arm_native.get('source_manifest')!=arm_source_ref or arm_native.get('checks')!=arm_checks_ref
                    or arm_native.get('original_checks')!=reference(C/'arm_write_barrier_checks_r1207/results.json')
                    or any(arm_native.get(k) is not True for k in ('all_passed','baseline_rejection_reproduced',
                        'candidate_original_native_armed','committed_callback_drain_passed','next_goal_different_baseline_passed'))
                    or arm_native.get('physical_steps')!=0 or arm_native.get('historical_raw_arm_replay') is not False
                    or arm_native.get('full_task_success') is not False or not arm_native.get('cases')):
                raise ValueError('ARM candidate plan/checks/constructed-native fixture binding differs')
            for case in arm_native['cases']:checked_path(case['result'])
            arm_config=read('production_graph/arm_write_barrier_candidate/configuration.json',required=True)
            arm_status=read('production_graph/virtual_execution/results.json',required=True)['status']
            arm_source=W/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/physical_reference_client.py'
            arm_source_text=arm_source.read_text()
            arm_class=next(n for n in ast.parse(arm_source_text).body
                if isinstance(n,ast.ClassDef) and n.name=='PhysicalReferenceLease')
            arm_method=next(n for n in arm_class.body if isinstance(n,ast.FunctionDef) and n.name=='arm')
            arm_callable=''.join(inspect.getblock(arm_source_text.splitlines(True)[arm_method.lineno-1:]))
            arm_frozen=json.loads(MANIFEST.read_bytes())['canonical_source_sha256']
            if (any(cfg.get('arm_write_barrier_candidate') is not True for cfg in
                    (actual_config,graph_config,execution_config,arm_status))
                    or arm_config.get('enabled') is not True
                    or arm_config.get('policy')!='isolated_arm_same_word_commit_barrier_v1'
                    or arm_config.get('source')!=reference(W/'simulation_validation/arm_write_barrier_candidate.py')
                    or arm_config.get('original_arm_source')!=reference(W/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/physical_reference_client.py')
                    or arm_config.get('original_arm_callable_sha256')!=hashlib.sha256(arm_callable.encode()).hexdigest()
                    or any(arm_frozen.get(arm_config[k]['path'])!=arm_config[k]['sha256']
                        for k in ('source','original_arm_source'))
                    or any(arm_config.get(k) is not False for k in ('production_source_modified','production_class_modified','original_arm_callable_modified'))
                    or arm_config.get('drain_budget_ns')!=100000000):
                raise ValueError('ARM lifecycle source/runtime activation differs')
            files=sorted((G/'arm_write_barrier_candidate').glob('[0-9]*.json'))
            if len(files)<2:raise ValueError('main and descent ARM lifecycle records required')
            accepted_by_hash={r['envelope_sha256']:r for r in accepted}
            bound_actions=[]
            for path in files:
                item=json.loads(path.read_bytes())
                if (item.get('policy')!=arm_config['policy'] or item.get('passed') is not True
                        or item.get('lifecycle_cleared') is not True
                        or any(item.get(k) is not False for k in ('source_timestamps_changed','action_bytes_changed','native_arm_predicates_changed','original_arm_retried','hardware_connected'))
                        or item.get('drain_budget_ns')!=100000000
                        or item['drain_deadline_ns']!=min(item['entered_ns']+100000000,item['deadline_ns'])
                        or item['deadline_ns']>item['fixed_start_ns']
                        or not item['entered_ns']<=item['drained_source_ns']<item['drain_deadline_ns']
                        or not item['drained_source_ns']<=item['exit_source_ns']<item['deadline_ns']):
                    raise ValueError('ARM lifecycle failed, changed source, or exceeded its fixed bounds')
                for name in ('action_goal.bin','template.bin','wire_plan.bin','physical_plan.bin'):
                    if checked_path(item[name])!=path.with_name(path.stem+'_'+name):
                        raise ValueError('ARM original input bytes escape this invocation')
                action=accepted_by_hash.get(item['action_goal.bin']['sha256'])
                if action is None or action['start_ns']!=item['fixed_start_ns']:
                    raise ValueError('retained original ARM envelope was not actually accepted')
                bound_actions.append(action['goal_id'])
                for entry in item['suppressed']:
                    step=entry['next_real_step']
                    if (not positive_int(step) or step>steps or step in suppressed_steps
                            or not item['entered_ns']<=entry['source_ns']<=item['exit_source_ns']
                            or entry['retained_write_stamp_ns']!=item['retained_write_stamp_ns']):
                        raise ValueError('ARM suppressed commit identity differs')
                    suppressed_steps.add(step)
                arm_reports.append(dict(record=reference(path),goal_id=action['goal_id'],suppressed=len(item['suppressed'])))
            if (len(bound_actions)!=len(set(bound_actions))
                    or set(bound_actions)!={r['goal_id'] for r in accepted[3:]}
                    or arm_status.get('arm_optional_commits_suppressed')!=len(suppressed_steps)):
                raise ValueError('ARM lifecycle/action or suppressed count is incomplete')
            arm_helper=checked_path(codec_prerequisites()['arm_owner_review_helper'])
            arm_spec=importlib.util.spec_from_file_location('isolated_arm_owner_readonly',arm_helper)
            arm_module=importlib.util.module_from_spec(arm_spec);arm_spec.loader.exec_module(arm_module)
            arm_owner_evidence=active_arm_owner_verifier(arm_module)(P,G,json.loads(MANIFEST.read_bytes()),
                actual_config,graph_config,execution_config,arm_config,arm_status,arm_reports,suppressed_steps)
        except (OSError,KeyError,TypeError,ValueError,AttributeError) as exc:
            arm_errors.append(type(exc).__name__+': '+str(exc))
        result['arm_write_barrier']=dict(reports=arm_reports,errors=arm_errors,owner_step_evidence=arm_owner_evidence,
            suppressed_commits=len(suppressed_steps),source_predicates_unchanged=True,
            actual_same_control_owner_steps_verified=not arm_errors,real_time_acceptance=False,
            retained_native_summary_regenerated=False,retained_source_manifest=reference(C/'source_manifest_r1207c.json'))
        check('actual_arm_lifecycle_handoff',not arm_errors,'ARM lifecycle evidence incomplete: '+'; '.join(arm_errors))

        quiesce_errors=[];quiesce_reports=[];drain_count=0;decoder_sources={}
        try:
            prefix='production_graph/quiesce_idle_drain_candidate/'
            directory=G/'quiesce_idle_drain_candidate'
            cfg=read(prefix+'configuration.json',required=True)
            policy='isolated_quiesce_terminal_idle_drain_v1'
            plan_ref=reference(C/'quiesce_idle_drain_plan_r1218/criteria.json')
            guard_ref=reference(C/'quiesce_idle_drain_plan_r1218/terminal_word_guard/criteria.json')
            checks_ref=reference(C/'quiesce_idle_drain_checks_r1219b/results.json')
            checks=json.loads(checked_path(checks_ref).read_bytes())
            criteria=json.loads((C/'quiesce_idle_drain_checks_r1219b/criteria.json').read_bytes())
            launch=json.loads((LAUNCH_ROOT/'criteria.json').read_bytes())
            runtime_plan=json.loads((RUNTIME_PLAN).read_bytes())
            plan=json.loads(checked_path(plan_ref).read_bytes())
            adapter=reference(W/'simulation_validation/quiesce_idle_drain_candidate.py')
            source=reference(W/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/physical_reference_client.py')
            frozen=json.loads(MANIFEST.read_bytes())['canonical_source_sha256']
            quiesce_source_ref=reference(C/'source_manifest_r1219.json')
            render_plan_ref=reference(C/'render_functional_policy_r1230/criteria.json')
            render_checks_ref=reference(C/'render_functional_checks_r1231/results.json')
            render_checks=json.loads(checked_path(render_checks_ref).read_bytes())
            render_source_ref=reference(C/'source_manifest_r1231.json')
            gripper_plan_ref=reference(C/'gripper_clock_plan_r1247/criteria.json')
            axis_plan_ref=reference(C/'gripper_clock_plan_r1247/axis_handoff/criteria.json')
            gripper_checks_ref=reference(C/'gripper_clock_checks_r1248/results.json')
            gripper_checks=json.loads(checked_path(gripper_checks_ref).read_bytes())
            if (checks.get('all_passed') is not True or checks.get('source_manifest')!=quiesce_source_ref
                    or checks.get('plan')!=plan_ref or checks.get('exact_collected_test_coverage') is not True
                    or checks.get('expected_total_cases')!=checks.get('total_cases')
                    or not positive_int(checks.get('total_cases')) or checks.get('physical_task_entries')!=0
                    or checks.get('simulation_phase_success') is not False
                    or criteria.get('terminal_word_guard')!=guard_ref
                    or criteria.get('previous_manifest')!=reference(C/'source_manifest_r1207c.json')
                    or runtime_plan.get('candidate_plan')!=gripper_plan_ref or runtime_plan.get('candidate_checks')!=gripper_checks_ref
                    or gripper_checks.get('all_passed') is not True or gripper_checks.get('source_manifest')!=reference(GRIPPER_SOURCE)
                    or gripper_checks.get('plan')!=gripper_plan_ref or gripper_checks.get('exact_collected_test_coverage') is not True
                    or launch.get('gripper_clock_plan')!=gripper_plan_ref or launch.get('gripper_clock_checks')!=gripper_checks_ref
                    or launch.get('gripper_axis_handoff_plan')!=axis_plan_ref
                    or launch.get('retained_render_source_manifest')!=render_source_ref
                    or launch.get('render_252_case_suite_reexecuted') is not False
                    or render_checks.get('all_passed') is not True or render_checks.get('source_manifest')!=render_source_ref
                    or render_checks.get('plan')!=render_plan_ref or render_checks.get('total_cases')!=252
                    or render_checks.get('exact_collected_test_coverage') is not True
                    or launch.get('retained_quiesce_source_manifest')!=quiesce_source_ref
                    or launch.get('retained_quiesce_result_rewritten') is not False
                    or launch.get('render_functional_plan')!=render_plan_ref
                    or launch.get('render_functional_checks')!=render_checks_ref
                    or runtime_plan.get('source_manifest')!=manifest
                    or launch.get('runtime_plan')!=reference(RUNTIME_PLAN)
                    or launch.get('quiesce_idle_drain_plan')!=plan_ref
                    or launch.get('quiesce_idle_drain_terminal_word_guard')!=guard_ref
                    or launch.get('quiesce_idle_drain_checks')!=checks_ref
                    or launch.get('quiesce_idle_drain_candidate') is not True
                    or '--quiesce-idle-drain-candidate' not in launch.get('argv',[])
                    or any(item.get('quiesce_idle_drain_candidate') is not True for item in (actual_config,graph_config))
                    or cfg.get('policy')!=policy or cfg.get('enabled') is not True or cfg.get('default')!='off'
                    or cfg.get('scope')!=dict(qualified_phase=True,virtual_execution=True,task_clock='physics')
                    or cfg.get('source')!=adapter or cfg.get('drain_budget_ns')!=100000000
                    or plan.get('original_source')!=source or plan.get('source_manifest')!=reference(C/'source_manifest_r1207c.json')
                    or any(frozen.get(ref['path'])!=ref['sha256'] for ref in (source,adapter))):
                raise ValueError('QUIESCE frozen plan/checks/source/runtime activation differs')
            source_text=checked_path(source).read_text()
            lease_class=next(n for n in ast.parse(source_text).body
                if isinstance(n,ast.ClassDef) and n.name=='PhysicalReferenceLease')
            method=next(n for n in lease_class.body if isinstance(n,ast.FunctionDef) and n.name=='quiesce')
            original=''.join(inspect.getblock(source_text.splitlines(True)[method.lineno-1:]))
            original_sha=hashlib.sha256(original.encode()).hexdigest()
            if original_sha!=plan.get('original_quiesce_callable_sha256') or original_sha!=cfg.get('original_quiesce_callable_sha256'):
                raise ValueError('original QUIESCE callable changed')
            query='    states = self.query(phases=(self.ACTIVE_IDLE, self.EXECUTING), armed=True)\n'
            reject='    if any(s.phase != self.EXECUTING or not s.goal_terminal for s in states):\n'
            dedented=textwrap.dedent(original)
            if dedented.count(query)!=1 or dedented.count(reject)!=1:
                raise ValueError('original QUIESCE derivation anchors differ')
            derived=dedented.replace(query,query+'    _candidate_observe(self, states)\n').replace(reject,
                '    if all(s.phase == self.ACTIVE_IDLE and s.goal_terminal for s in states):\n'
                '        return _candidate_drain(self, states)\n'+reject)
            patch=''.join(difflib.unified_diff(dedented.splitlines(True),derived.splitlines(True),
                fromfile='original_quiesce',tofile='isolated_quiesce'))
            decoders,decoder_sources=original_message_decoders()
            leases=sorted(directory.glob('lease_[0-9]*'))
            if not leases or [p.name for p in leases]!=['lease_%06d'%i for i in range(1,len(leases)+1)]:
                raise ValueError('QUIESCE lease installation sequence missing/incomplete')
            accepted_by_hash={row['envelope_sha256']:row for row in accepted}

            def terminal_reference(state):
                return [list(state.sdk_counts),list(state.physical_reference_rad),list(state.wire_positions_rad),
                    state.action_goal_id,state.action_goal_stamp_ns,state.goal_token,state.goal_status,state.goal_error_code]

            def ready(states):
                return all(s.phase==2 and s.goal_terminal and s.pending_complete and s.stationary for s in states)

            for lease_directory in leases:
                relative=str(lease_directory.relative_to(P))+'/'
                lease_cfg=read(relative+'configuration.json',required=True)
                if (lease_cfg.get('policy')!=policy or lease_cfg.get('original_source')!=source
                        or lease_cfg.get('drain_budget_ns')!=100000000
                        or any(lease_cfg.get(k) is not False for k in ('production_source_modified','production_class_modified','raw_query_requests_captured'))):
                    raise ValueError('QUIESCE lease derivation configuration differs')
                for key,name,expected in (('original_quiesce','original_quiesce.py',original),
                        ('derived_quiesce','derived_quiesce.py',derived),('patch','derivative.patch',patch)):
                    raw=read(relative+name,json_data=False,required=True)
                    if raw!=expected.encode() or checked_path(lease_cfg[key])!=lease_directory/name:
                        raise ValueError('QUIESCE derivation changed an unapproved original branch')
                files=sorted(lease_directory.glob('[0-9]*.json'))
                if [p.stem for p in files]!=['%06d'%i for i in range(1,len(files)+1)]:
                    raise ValueError('QUIESCE per-lease call sequence is incomplete')
                for path in files:
                    item=read(str(path.relative_to(P)),required=True)
                    if (item.get('policy')!=policy or item.get('passed') is not True
                            or item.get('lifecycle_cleared') is not True or item.get('drain_budget_ns')!=100000000
                            or type(item.get('drain_entered')) is not bool
                            or any(item.get(k) is not False for k in ('raw_query_requests_captured','historical_raw_request_replay',
                                'source_timestamps_changed','keepalives_suppressed','native_predicates_changed','arm_or_quiesce_retried'))):
                        raise ValueError('QUIESCE call failed or its scope/lifecycle differs')
                    values={}
                    for key,kind in (('action_goal.bin','action'),('template.bin','template'),
                            ('wire_plan.bin','trajectory'),('physical_plan.bin','trajectory')):
                        raw_path=checked_path(item[key])
                        if raw_path!=path.with_name(path.stem+'_'+key):
                            raise ValueError('QUIESCE raw input reference escapes its invocation')
                        values[kind if kind!='trajectory' else key]=decode_original_message(kind,raw_path.read_bytes(),decoders)
                    template=values['template'];action=values['action']
                    accepted_action=accepted_by_hash.get(item['action_goal.bin']['sha256'])
                    if (accepted_action is None or accepted_action['goal_id']!=action.goal_id.id
                            or accepted_action['start_ns']!=action.goal.trajectory.header.stamp.to_nsec()
                            or any(item.get(k)!=getattr(template,k) for k in ('binding_id','episode_id','goal_token',
                                'model_sha256','proof_sha256','wire_trajectory_sha256','physical_trajectory_sha256'))
                            or item['wire_trajectory_sha256']!=hashlib.sha256(message_bytes(values['wire_plan.bin'].joint_trajectory)).hexdigest()
                            or item['physical_trajectory_sha256']!=hashlib.sha256(message_bytes(values['physical_plan.bin'].joint_trajectory)).hexdigest()):
                        raise ValueError('QUIESCE original action/trajectory/template binding differs')
                    absolute_ns=min(template.deadline_ns,template.episode_deadline_ns)
                    if (not positive_int(item.get('call_source_ns')) or not positive_int(item.get('completed_source_ns'))
                            or not template.issued_ns<=item['call_source_ns']<=item['completed_source_ns']<absolute_ns
                            or any(type(item.get(k)) not in (int,float) or not math.isfinite(item[k]) for k in ('call_clock','completed_clock'))
                            or item['completed_clock']<item['call_clock']):
                        raise ValueError('QUIESCE original source clocks/deadlines differ')
                    queries=item.get('queries',[]);decoded=[]
                    previous_ns=item['call_source_ns'];previous_clock=item['call_clock']
                    if not queries:raise ValueError('QUIESCE lacks original returned QUERY states')
                    for query_row in queries:
                        now=query_row['observed_source_ns'];clock=query_row['observed_clock']
                        if (type(now) is not int or type(clock) not in (int,float) or not math.isfinite(clock)
                                or not previous_ns<=now<=item['completed_source_ns']
                                or not previous_clock<=clock<=item['completed_clock']
                                or len(query_row.get('states',[]))!=2):
                            raise ValueError('QUIESCE query source order or paired endpoints differ')
                        previous_ns,previous_clock=now,clock
                        states=[]
                        for row in query_row['states']:
                            raw=bytes.fromhex(row['serialized_hex'])
                            if hashlib.sha256(raw).hexdigest()!=row['sha256']:
                                raise ValueError('QUIESCE retained native state bytes changed')
                            state=decode_original_message('state',raw,decoders)
                            projection=dict(source_ns=state.header.stamp.to_nsec(),phase=int(state.phase),code=state.code,
                                binding_id=state.binding_id,goal_token=state.goal_token,action_goal_id=state.action_goal_id,
                                goal_terminal=bool(state.goal_terminal),goal_status=int(state.goal_status),
                                goal_error_code=int(state.goal_error_code),pending_complete=bool(state.pending_complete),
                                stationary=bool(state.stationary),sdk_counts=list(state.sdk_counts),sdk_stamp_ns=int(state.sdk_stamp_ns),
                                request_sequence=int(state.request_sequence),last_command_sequence=int(state.last_command_sequence))
                            if (any(row.get(k)!=value for k,value in projection.items()) or state.phase not in (2,4)
                                    or not state.evidence_valid or not 0<=now-state.header.stamp.to_nsec()<=500000000
                                    or any(getattr(state,k)!=getattr(template,k) for k in ('binding_id','previous_binding_id',
                                        'owner_token','epoch_ns','selection_generation','plan_sha256','model_sha256','deadline_ns',
                                        'episode_id','episode_deadline_ns','goal_token','proof_sha256','physical_trajectory_sha256',
                                        'wire_trajectory_sha256','stop_duration_sec'))
                                    or list(state.bias_rad)!=list(template.bias_rad)
                                    or state.action_goal_id!=action.goal_id.id or state.action_goal_stamp_ns!=action.goal_id.stamp.to_nsec()
                                    or not math.isfinite(state.monotonic_remaining_sec)
                                    or not 0.<state.monotonic_remaining_sec<=template.episode_duration_sec+1e-6
                                    or not math.isfinite(state.outer_monotonic_remaining_sec)
                                    or not 0.<state.outer_monotonic_remaining_sec<=template.maximum_duration_sec+1e-6):
                                raise ValueError('QUIESCE raw paired state projection/source/identity differs')
                            states.append(state)
                        decoded.append(states)
                    if item['drain_entered']:
                        drain_count+=1
                        if (ready(decoded[0]) or len(decoded)<2
                                or not all(s.phase==2 and s.goal_terminal for states in decoded for s in states)
                                or tuple(decoded[0][0].sdk_counts)!=tuple(decoded[0][1].sdk_counts)
                                or decoded[0][0].goal_status!=decoded[0][1].goal_status
                                or decoded[0][0].goal_error_code!=decoded[0][1].goal_error_code
                                or not ready(decoded[-1])
                                or item['drain_deadline_ns']!=min(absolute_ns,item['entered_ns']+100000000)
                                or item['drain_deadline_clock']!=min(item['local_deadline'],item['outer_deadline'],item['entered_clock']+.1)
                                or not item['call_source_ns']<=item['entered_ns']<=item['drained_ns']<item['drain_deadline_ns']
                                or not item['call_clock']<=item['entered_clock']<=item['drained_clock']<item['drain_deadline_clock']
                                or not queries[-1]['observed_source_ns']<=item['drained_ns']<=item['completed_source_ns']
                                or not queries[-1]['observed_clock']<=item['drained_clock']<=item['completed_clock']
                                or item['completed_clock']>=min(item['local_deadline'],item['outer_deadline'])
                                or any([terminal_reference(s) for s in states]!=item['retained_terminal_references'] for states in decoded)
                                or item['returned_state_sha256']!=[row['sha256'] for row in queries[-1]['states']]):
                            raise ValueError('QUIESCE drain did not preserve terminal words and bounded original ready states')
                    elif ready(decoded[0]):
                        if len(decoded)!=1 or item['returned_state_sha256']!=[row['sha256'] for row in queries[0]['states']]:
                            raise ValueError('original ready-idle return changed')
                    elif not (len(decoded)==1 and all(s.phase==4 and s.goal_terminal for s in decoded[0])):
                        raise ValueError('unmodified original executing branch entry differs')
                    quiesce_reports.append(dict(record=reference(path),goal_id=action.goal_id.id,
                        original_action=item['action_goal.bin'],drain_entered=item['drain_entered'],
                        paired_queries=len(queries),passed=True,lifecycle_cleared=True))
            if not quiesce_reports:raise ValueError('no actual QUIESCE call report')
        except (OSError,KeyError,TypeError,ValueError,AttributeError,ImportError,struct.error) as exc:
            quiesce_errors.append(type(exc).__name__+': '+str(exc))
        result['quiesce_idle_drain']=dict(reports=quiesce_reports,errors=quiesce_errors,
            all_reported_calls_passed=bool(quiesce_reports) and not quiesce_errors,
            actual_drain_calls=drain_count,drain_branch_exercised=bool(drain_count),
            original_message_decoders=decoder_sources,raw_query_requests_captured=False,
            historical_raw_request_replay=False,native_state_bytes_decoded=True if quiesce_reports else False,
            scope='actual isolated lease calls; original returned state bytes, not raw QUERY request replay',
            real_time_acceptance=False,retained_fixture_source_manifest=reference(C/'source_manifest_r1219.json'),
            retained_279_case_suite_reexecuted=False)
        check('actual_quiesce_idle_drain_handoff',not quiesce_errors,
            'QUIESCE activation/derivation/original-state lifecycle incomplete: '+'; '.join(quiesce_errors))
        # The new policy record never replaces the original world endpoint predicate.
        try:
            finger_lineage=finger_source_lineage()
            policy_plan=json.loads(checked_path(reference(FINGER_PLAN)).read_bytes())
            addendum_ref=reference(C/'finger_policy_plan_r1262/partial_and_priority_addendum.json')
            addendum=json.loads(checked_path(addendum_ref).read_bytes())
            if (addendum.get('parent')!=reference(FINGER_PLAN) or addendum.get('other_hard_guards_changed') is not False
                    or addendum.get('physical_model_changed') is not False or addendum.get('threshold_changed') is not False):
                raise ValueError('partial coverage/original guard-priority addendum differs')
            policy_checks=json.loads(checked_path(reference(FINGER_CHECKS)).read_bytes())
            controls_plan_ref=reference(FINGER_CONTROLS_PLAN)
            controls=json.loads(checked_path(reference(FINGER_CONTROLS)).read_bytes())
            controls_isolation=json.loads(checked_path(reference(FINGER_CONTROLS.parent/'isolation_result.json')).read_bytes())
            policy_launch=json.loads((LAUNCH_ROOT/'criteria.json').read_bytes())
            policy_runtime=json.loads((RUNTIME_PLAN).read_bytes())
            run_command=read('command.json',required=True)
            round_record=read('round_00/results.json',required=True)
            round_configuration=read('round_00/configuration_criteria.json',required=True)
            finger_report=read('round_00/closure_finger_tracking.json',required=True)
            if (not isinstance(round_record,dict) or round_record!=round_zero
                    or not isinstance(round_configuration,dict) or not isinstance(finger_report,dict)):
                raise ValueError('original world round/configuration/finger measurement records absent or differ')
            required_scope=dict(closure_phase_study=True,closure_phase_qualification=True,
                virtual_execution=True,task_clock='physics',rounds=1,qualify_stability=True,
                production_graph_config=True)
            if (policy_plan.get('policy')!=FINGER_POLICY or policy_plan.get('default_policy')!='strict'
                    or policy_plan.get('raw_error_threshold_m')!=.001 or policy_plan.get('threshold_raised') is not False
                    or policy_plan.get('required_scope')!=required_scope
                    or policy_plan.get('previous_source_manifest')!=reference(RESPONSE_SOURCE)
                    or policy_plan.get('maximum_fresh_complete_task_entries')!=1
                    or policy_plan.get('automatic_retry') is not False
                    or policy_plan.get('hardware_connected') is not False or policy_plan.get('lift_tested') is not False
                    or policy_plan.get('full_task_success') is not None):
                raise ValueError('frozen exact policy/scope/default/threshold/finite-entry plan differs')
            for field in ('original_endpoint_and_loaded_opposed_contact_predicates_unchanged',
                    'original_sdk_codec_and_50Hz_cadence_unchanged','physical_model_unchanged',
                    'preserve_all_other_numeric_range_force_mimic_arm_feedback_geometry_collision_checks',
                    'strict_exceedance_always_forbids_static_stability_qualification',
                    'per_step_error_and_counterfactual_recomputed_from_raw_trace_required',
                    'full_chain_review_must_preserve_existing_26_checks'):
                if policy_plan.get(field) is not True:raise ValueError('policy plan invariant absent: '+field)
            individual_case_proof=verify_policy_check_cases(policy_checks,reference(FINGER_SOURCE))
            if (policy_checks.get('all_passed') is not True or policy_checks.get('source_manifest')!=reference(FINGER_SOURCE)
                    or policy_checks.get('plan')!=reference(FINGER_PLAN)
                    or policy_checks.get('exact_collected_test_coverage') is not True
                    or policy_checks.get('expected_total_cases')!=438
                    or policy_checks.get('total_cases')!=policy_checks['expected_total_cases']
                    or policy_checks.get('physical_task_entries')!=0
                    or policy_checks.get('simulation_phase_success') is not False
                    or set(individual_case_proof['changed_sources'])!=set(finger_lineage['transitions'][1]['changed'])
                    or set(individual_case_proof['added_sources'])!=set(finger_lineage['transitions'][1]['added'])):
                raise ValueError('new policy exact source-bound collected checks incomplete')
            for record in (policy_launch,policy_runtime):
                for field,path in (('finger_policy_plan',FINGER_PLAN),('finger_policy_checks',FINGER_CHECKS),
                        ('physical_controls_plan',FINGER_CONTROLS_PLAN),('physical_controls',FINGER_CONTROLS),
                        ('finger_controls_sealing',FINGER_CONTROLS.parent/'sealing_receipt.json'),
                        ('finger_diagnostic_sealing',C/'finger_response_r1261/sealing_receipt.json')):
                    if record.get(field)!=reference(path):raise ValueError('actual runtime prerequisite ref differs: '+field)
                if (record.get('source_manifest')!=manifest
                        or record.get('finger_policy_addendum')!=addendum_ref
                        or record.get('retained_gripper_source_manifest')!=reference(GRIPPER_SOURCE)
                        or record.get('closure_finger_tracking_policy')!=FINGER_POLICY):
                    raise ValueError('actual candidate/current source activation differs')
            if (policy_runtime.get('candidate_plan')!=reference(C/'gripper_clock_plan_r1247/criteria.json')
                    or policy_runtime.get('candidate_checks')!=reference(C/'gripper_clock_checks_r1248/results.json')
                    or policy_runtime.get('legacy_candidate_fields_describe_retained_gripper_clock') is not True
                    or policy_runtime.get('required_total_chain_checks')!=32
                    or policy_runtime.get('maximum_fresh_complete_task_entries')!=1):
                raise ValueError('retained runtime compatibility fields/new finite check scope differs')
            if (policy_launch.get('runtime_plan')!=reference(RUNTIME_PLAN)
                    or run_command.get('manifest')!=str(MANIFEST)
                    or run_command.get('manifest_sha256')!=manifest['sha256']):
                raise ValueError('actual isolated worker command/source binding differs')
            for argv in (policy_launch.get('argv'),run_command.get('command')):
                option_once(argv,'--closure-finger-tracking-policy',FINGER_POLICY)
                option_once(argv,'--task-clock','physics');option_once(argv,'--rounds','1')
                option_once(argv,'--closure-phase-qualification',actual_config['closure_phase_qualification']['path'])
                for flag in ('--closure-phase-study','--virtual-execution','--qualify-stability'):option_once(argv,flag)
            for config in (actual_config,round_configuration):
                if (config.get('closure_finger_tracking_policy')!=FINGER_POLICY
                        or config.get('task_clock')!='physics' or type(config.get('planned_rounds')) is not int or config.get('planned_rounds')!=1
                        or config.get('closure_phase_study') is not True
                        or config.get('virtual_execution') is not True or config.get('qualification_enabled') is not True
                        or config.get('closure_phase_qualification')!=actual_config.get('closure_phase_qualification')
                        or config.get('engineering_stability_criteria',{}).get('max_finger_error_m')!=.001):
                    raise ValueError('actual owner policy/scope/original threshold configuration differs')
            if (finger_audit is None or trace_error or finger_audit.rows!=steps
                    or not isinstance(world,dict) or type(world.get('checked_steps')) is not int
                    or world['checked_steps']!=steps or not positive_int(world.get('closing_steps'))
                    or world['closing_steps']!=finger_audit.closing):
                raise ValueError('complete actual finger/world step and phase coverage missing')
            expected=finger_audit.expected_report(steps,world)
            expected.update(run_id=worker['run_id'],cycle=0,termination=result['termination'],
                source=reference(W/'simulation_validation/closure_finger_tracking.py'),
                configuration=reference(P/'round_00/configuration_criteria.json'))
            if json.dumps(finger_report,sort_keys=True,separators=(',',':'),allow_nan=False)!=json.dumps(expected,sort_keys=True,separators=(',',':'),allow_nan=False):
                differences=sorted(k for k in set(finger_report)|set(expected) if finger_report.get(k)!=expected.get(k))
                raise ValueError('owner finger summary differs from independent raw trace: '+','.join(differences))
            if round_record.get('stability_measurements',{}).get('max_finger_error_m')!=finger_audit.peak['error_m']:
                raise ValueError('original owner maximum finger error differs from independent world trace')
            if round_record.get('closure_finger_tracking')!=reference(P/'round_00/closure_finger_tracking.json'):
                raise ValueError('original round does not bind this exact physical measurement record')
            if finger_audit.crossings and (round_record.get('stability_qualified') is not False
                    or worker.get('stability_qualified') is not False):
                raise ValueError('crossed static engineering criterion was incorrectly qualified')
            physical_control_proof=verify_physical_controls_schema(controls,controls_isolation,controls_plan_ref,reference(FINGER_SOURCE))
            finger_policy_evidence=dict(plan=reference(FINGER_PLAN),checks=reference(FINGER_CHECKS),
                physical_controls_plan=controls_plan_ref,physical_controls=reference(FINGER_CONTROLS),
                physical_controls_isolation=reference(FINGER_CONTROLS.parent/'isolation_result.json'),
                source_lineage=finger_lineage,individual_checks=individual_case_proof,raw_trace_audit=expected,
                physical_control_proof=physical_control_proof,
                finger_controls_sealing=reference(FINGER_CONTROLS.parent/'sealing_receipt.json'),
                finger_diagnostic_sealing=reference(C/'finger_response_r1261/sealing_receipt.json'),
                static_stability_qualification_passed=worker.get('stability_qualified'),
                physical_closure_inferred_from_error_record=False,all_previous_26_checks_preserved=True)
        except (OSError,KeyError,TypeError,ValueError,AttributeError) as exc:
            finger_policy_errors.append(type(exc).__name__+': '+str(exc))
        result['dynamic_closure_finger_policy']=dict(errors=finger_policy_errors,evidence=finger_policy_evidence,
            source_lineage=finger_lineage,accepted=not finger_policy_errors,
            strict_static_qualification_overridden=False,original_world_loaded_predicate_unchanged=True)
        check('actual_dynamic_closure_finger_policy',not finger_policy_errors,
            'explicit dynamic closure finger measurement/source/controls audit incomplete: '+'; '.join(finger_policy_errors))
        terminal_errors=[];terminal_evidence={}
        try:
            # This gate must record its own outcome if the preceding check
            # fails before reading one of these independently available inputs.
            terminal_launch=json.loads(checked_path(reference(LAUNCH_ROOT/'criteria.json')).read_bytes())
            terminal_runtime=json.loads(checked_path(reference(RUNTIME_PLAN)).read_bytes())
            terminal_command=read('command.json',required=True)
            terminal_round_config=read('round_00/configuration_criteria.json',required=True)
            if not all(isinstance(item,dict) for item in (terminal_launch,terminal_runtime,terminal_command,terminal_round_config)):
                raise ValueError('terminal policy/command/round records absent')
            exit_plan_ref=reference(ENDPOINT_PLAN)
            exit_plan=json.loads(checked_path(exit_plan_ref).read_bytes())
            exit_checks=json.loads(checked_path(reference(ENDPOINT_CHECKS)).read_bytes())
            exit_check_proof=verify_endpoint_checks(exit_checks,reference(ENDPOINT_SOURCE),exit_plan_ref)
            if (exit_plan.get('default_enabled') is not False or exit_plan.get('optional_flag')!=ENDPOINT_FLAG
                    or exit_plan.get('maximum_extra_actual_steps')!=10 or exit_plan.get('source_step_ns')!=2_000_000
                    or exit_plan.get('original_message_delay_ns')!=2_000_000 or exit_plan.get('source_drain_limit_ns')!=20_000_000
                    or exit_plan.get('maximum_complete_task_entries')!=1 or exit_plan.get('automatic_retry') is not False):
                raise ValueError('finite one-period terminal policy differs')
            for key in ('real_physics_only_advances_clock','message_bytes_stamps_success_unchanged',
                    'hold_only_original_decoded_eight_axis_ctrl','all_existing_per_step_checks_unchanged',
                    'inactive_grasp_state_and_task_event_actual_delivery_required',
                    'bind_initial_entry_plan_and_replanned_closure_plan_to_same_invocation',
                    'no_lift_or_new_action_allowed','deadline_and_original_stalled_source_watchdog_unchanged',
                    'task_state_schedule_source_unchanged','closure_phase_adapter_source_unchanged',
                    'expected_stop_preserves_original_exception_traceback','other_exceptions_remain_fatal',
                    'original_task_success_never_fabricated'):
                if exit_plan.get(key) is not True:raise ValueError('terminal invariant absent: '+key)
            for record in (terminal_launch,terminal_runtime):
                if (record.get('endpoint_exit_plan')!=exit_plan_ref
                        or record.get('endpoint_exit_checks')!=reference(ENDPOINT_CHECKS)
                        or record.get('retained_finger_source_manifest')!=reference(FINGER_SOURCE)
                        or record.get(ENDPOINT_FLAG) is not True):
                    raise ValueError('actual terminal candidate/source/prerequisite activation differs')
            for argv in (terminal_launch.get('argv'),terminal_command.get('command')):
                option_once(argv,'--closure-endpoint-handshake-candidate')
            for config in (actual_config,terminal_round_config):
                if config.get(ENDPOINT_FLAG) is not True:raise ValueError('physical owner terminal opt-in absent')
            terminal_evidence=verify_terminal_handoff(read,worker,graph,parent,child,endpoint,closed_wire,steps,sensor_epoch,terminal_window)
            if not finger_lineage or len(finger_lineage.get('transitions',[]))<3:
                raise ValueError('terminal historical source transition unavailable; see finger-policy audit')
            terminal_evidence.update(plan=exit_plan_ref,checks=reference(ENDPOINT_CHECKS),new_source_check_proof=exit_check_proof,
                source_transition=finger_lineage['transitions'][2],retained_finger_source=reference(FINGER_SOURCE))
            if trace_error is not None:raise ValueError('terminal physical trace audit incomplete')
        except (OSError,KeyError,TypeError,ValueError,AttributeError,ImportError,struct.error) as exc:
            terminal_errors.append(type(exc).__name__+': '+str(exc))
        result['actual_terminal_handoff']=dict(errors=terminal_errors,evidence=terminal_evidence,
            original_production_success_claimed=False,expected_control_stop_is_not_a_task_success=True)
        check('actual_original_inactive_terminal_handoff',not terminal_errors,
            'actual bounded terminal delivery/False response/expected-stop audit incomplete: '+'; '.join(terminal_errors))
        completion_errors=[];completion_evidence={}
        try:
            completion_evidence=verify_completion_source_loop(read,actual_config,graph_config,graph,result['actions'],sensor_epoch)
        except (OSError,KeyError,TypeError,ValueError,AttributeError,ImportError,struct.error) as exc:
            completion_errors.append(type(exc).__name__+': '+str(exc))
        result['completion_source_deadline_loop']=dict(errors=completion_errors,evidence=completion_evidence)
        check('actual_completion_source_deadline_loop',not completion_errors,
            'actual completion source-deadline loop evidence incomplete: '+'; '.join(completion_errors))
        storage_errors=[];storage_evidence={}
        try:
            master_storage=json.loads(checked_path(reference(MASTER_PATH)).read_bytes())
            runtime_storage=json.loads(checked_path(reference(RUNTIME_PLAN)).read_bytes())
            launch_storage=json.loads(checked_path(reference(LAUNCH_ROOT/'criteria.json')).read_bytes())
            prerequisites=codec_prerequisites()
            for active_record in (master_storage,runtime_storage,launch_storage):
                for field in ('codec_source_plan','sensor_stream_codec_record','codec_checks','codec_benchmark','absolute_budget_plan','arrival_source_plan','arrival_input_capture_record','arrival_checks','perception_candidate_record','perception_candidate_plan','retained_caller_checks'):
                    if active_record.get(field)!=prerequisites[field]:
                        raise ValueError('actual storage prerequisite binding differs: '+field)
                if active_record.get('codec_support')!=reference(CODEC_SUPPORT):
                    raise ValueError('read-only storage support artifact differs')
            storage_evidence=actual_codec_evidence(P,worker)
        except (OSError,KeyError,TypeError,ValueError,AttributeError,ImportError) as exc:
            storage_errors.append(type(exc).__name__+': '+str(exc))
        result['sensor_stream_codec']=dict(errors=storage_errors,evidence=storage_evidence,
            original_29_physical_predicates_preserved=True,sensor_or_control_authority=False)
        check('actual_lossless_sensor_stream_codec',not storage_errors,
            'actual standard lossless sensor codec evidence failed: '+'; '.join(storage_errors))
        diagnostic_errors=[];diagnostic_evidence={}
        try:diagnostic_evidence=actual_arrival_diagnostic(P)
        except (OSError,KeyError,TypeError,ValueError,AttributeError,ImportError) as exc:
            diagnostic_errors.append(type(exc).__name__+': '+str(exc))
        result['arrival_input_capture_diagnostic']=dict(errors=diagnostic_errors,evidence=diagnostic_evidence,
            geometry_or_physical_authority=False,live_source_frames_not_fixed_replay=True)
        check('actual_arrival_input_capture_dataset',not diagnostic_errors,
            'arrival diagnostic dataset incomplete: '+'; '.join(diagnostic_errors))
        caller_errors=[];caller_binding={};caller_behavior={};caller_behavior_errors=[]
        try:caller_binding=actual_perception_candidate_binding(P)
        except (OSError,KeyError,TypeError,ValueError,AttributeError,ImportError) as exc:
            caller_errors.append(type(exc).__name__+': '+str(exc))
        try:caller_behavior=actual_caller_freeze_behavior(P)
        except (OSError,KeyError,TypeError,ValueError,AttributeError,ImportError) as exc:
            caller_behavior_errors.append(type(exc).__name__+': '+str(exc))
        result['perception_candidate']=dict(binding_errors=caller_errors,binding=caller_binding,
            behavior_errors=caller_behavior_errors,actual_freeze_behavior=caller_behavior,
            module_load_is_not_algorithm_acceptance=True)
        check('actual_perception_candidate_loaded',not caller_errors,
            'actual fixed perception caller import/binding incomplete: '+'; '.join(caller_errors))
        # Parameter-only contrast custody; never turns diagnostic/performance into physical success.
        try:
            def schedule_read(relative):
                return json.loads(checked_path(reference(P/relative)).read_bytes())
            schedule=schedule_read('production_graph_process/thread_schedule.json')
            schedule_runtime=schedule_read('production_graph_process/runtime.json')
            schedule_config=schedule_read('production_graph_process/configuration.json')
            schedule_affinity=schedule_read('production_graph_process/cpu_affinity.json')
            schedule_pid=schedule_runtime['pid']
            if type(schedule_pid) is not int or schedule_pid<=0:
                raise ValueError('actual graph PID invalid')
            schedule_audit=schedule_read('imports.'+str(schedule_pid)+'.json')
            schedule_source=reference(W/'simulation_validation/graph_thread_schedule.py')
            bound_schedule=[item for item in schedule_audit['sources'] if item['path']==schedule_source['path']]
            if not (schedule['pid']==schedule_affinity['pid']==schedule_audit['pid']==schedule_pid
                and schedule_affinity['role']=='graph' and schedule_config['graph_thread_switch_ms']==.1
                and schedule_audit['complete'] is True and not schedule_audit['violations']
                and len(bound_schedule)==1 and bound_schedule[0]['category']=='project'
                and bound_schedule[0]['sha256']==bound_schedule[0]['expected_sha256']==schedule_source['sha256']
                ==json.loads(MANIFEST.read_bytes())['canonical_source_sha256'][schedule_source['path']]):
                raise ValueError('actual graph scheduling module/config/PID binding differs')
            master=json.loads(checked_path(reference(MASTER_PATH)).read_bytes())
            launch=json.loads(checked_path(reference(LAUNCH_ROOT/'criteria.json')).read_bytes())
            if not (master['selected_single_factor']==launch['selected_single_factor']==B_FACTOR
                and master['buffered_reader_candidate_enabled'] is launch['buffered_reader_candidate_enabled'] is False
                and master['continuation']==launch['continuation']==reference(ACTIVE_CONTINUATION)
                and schedule['requested_ms']==.1 and type(schedule['actual_sec']) in (int,float)
                and abs(schedule['actual_sec']-.0001)<=1e-12
                and schedule['scope']=='this isolated graph interpreter only'
                and all(schedule[k] is False for k in ('clock_functions_changed','physics_timestep_changed',
                    'original_deadlines_changed','asynchronous_commit','actual_os_scheduling_guaranteed'))):
                raise ValueError('actual isolated graph scheduling factor differs')
            result['retained_thread_switch_binding']=dict(passed=True,actual_schedule=reference(P/'production_graph_process/thread_schedule.json'),
                actual_graph_import=reference(P/('imports.'+str(schedule_pid)+'.json')),actual_schedule_source=schedule_source,
                interpreter_quantization_tolerance_sec=1e-12,physical_threshold_changed=False,
                previous_review=PREVIOUS_REVIEW_REF,schedule_parameter_unchanged=True,buffered_reader_candidate_enabled=False,
                full_task_speedup_claimed=False,real_time_performance_accepted=False)
        except (OSError,KeyError,TypeError,ValueError,AttributeError) as exc:
            result['retained_thread_switch_binding']=dict(passed=False,error=type(exc).__name__+': '+str(exc),
                original30_acceptance_unchanged=True,full_task_speedup_claimed=False)
        # Actual clock import/construction is separate from original30 predicates.
        try:
            result['clock_publication_binding']=actual_clock_publication_binding(P)
        except (OSError,KeyError,TypeError,ValueError,AttributeError) as exc:
            result['clock_publication_binding']=dict(passed=False,error=type(exc).__name__+': '+str(exc),
                original30_acceptance_unchanged=True)
        # Recording-codec evidence is independent of the unchanged32 physical/caller/observer predicates.
        try:
            result['support_diagnostic_runtime_evidence']=actual_support_diagnostic_evidence(P)
        except (OSError,KeyError,TypeError,ValueError,AttributeError) as exc:
            result['support_diagnostic_runtime_evidence']=dict(passed=False,error=type(exc).__name__+': '+str(exc),
                original30_acceptance_unchanged=True)
        # A resource stop is a separate observed outcome, not an algorithm rejection.
        try:
            sample_ref=reference(CASE['load_output']+'/results.json')
            sample=json.loads(checked_path(sample_ref).read_bytes())
            budget_ref=reference(MASTER_PATH.parent/'absolute_budget.json')
            if (sample['batch_plan']!=MASTER_REF or sample['absolute_budget_plan']!=budget_ref
                    or sample['launch_criteria']!=reference(LAUNCH_ROOT/'criteria.json')
                    or type(sample['resource_limit_reached']) is not bool or sample.get('unit')!=TASK
                    or sample.get('helper')!=json.loads(checked_path(MASTER_REF).read_bytes())['load_helper']
                    or sample.get('physical_steps_executed_by_sampler')!=0):
                raise ValueError('actual resource outcome owner/budget identity differs')
            stop_path=P/'display_stop.json';stop_ref=None;confirmed=False
            if stop_path.exists():
                stop_ref=reference(stop_path);stop=json.loads(checked_path(stop_ref).read_bytes())
                if stop.get('reason')=='declared_absolute_storage_budget_stop_line':
                    latest=json.loads((P/'latest.json').read_bytes())
                    if (sample['resource_limit_reached'] is not True
                            or stop.get('absolute_budget_plan')!=budget_ref or stop.get('run_id')!=latest['run_id']
                            or stop.get('stop_available_bytes')!=sample['stop_available_bytes']):
                        raise ValueError('resource stop file source/owner binding differs')
                    confirmed=True
            result['resource_stage_outcome']=dict(evidence_complete=True,sampler=sample_ref,stop_file=stop_ref,
                resource_limit_observed=sample['resource_limit_reached'],resource_stop_file_confirmed=confirmed,
                outcome=('resource_stop_file_confirmed' if confirmed else 'limit_observed_without_confirmed_resource_stop'
                    if sample['resource_limit_reached'] else 'resource_limit_not_observed'),
                minimum_available_bytes_observed=sample['minimum_available_bytes_observed'],
                maximum_global_growth_observed_bytes=sample['maximum_global_growth_observed_bytes'],
                stop_available_bytes=sample['stop_available_bytes'],resource_stop_is_algorithm_failure=False,
                resource_stop_does_not_count_as_pass=True,original32_predicates_unchanged=True,
                resource_stop_is_not_hard_byte_ceiling=True)
        except (OSError,KeyError,TypeError,ValueError,AttributeError) as exc:
            result['resource_stage_outcome']=dict(evidence_complete=False,outcome='unknown',
                error=type(exc).__name__+': '+str(exc),resource_stop_is_algorithm_failure=False,
                resource_stop_does_not_count_as_pass=True,original32_predicates_unchanged=True)
        # CPU startup binding and descriptive sampling are separate from original30/diagnostic acceptance.
        try:
            cpu_ref=codec_prerequisites()['affinity_evidence_helper'];cpu_path=checked_path(cpu_ref)
            cpu_spec=importlib.util.spec_from_file_location('isolated_affinity_readonly',cpu_path)
            cpu_module=importlib.util.module_from_spec(cpu_spec);cpu_spec.loader.exec_module(cpu_module)
            cpu_startup=cpu_module.verify_startup_roles(P,reference(MANIFEST))
            result['cpu_policy_binding']=dict(passed=True,helper=cpu_ref,proof=cpu_startup,
                independent_of_original30=True,real_time_acceptance=False)
        except (OSError,KeyError,TypeError,ValueError,AttributeError) as exc:
            result['cpu_policy_binding']=dict(passed=False,error=type(exc).__name__+': '+str(exc),
                independent_of_original30=True,real_time_acceptance=False)
        if result['cpu_policy_binding']['passed']:
            try:
                result['cpu_affinity_observation']=cpu_module.summarize_samples(Path(CASE['load_output'])/'samples.jsonl',cpu_startup)
            except (OSError,KeyError,TypeError,ValueError,AttributeError) as exc:
                result['cpu_affinity_observation']=dict(complete_continuous_coverage_claimed=False,error=type(exc).__name__+': '+str(exc))
        else:
            result['cpu_affinity_observation']=dict(complete_continuous_coverage_claimed=False,not_evaluated='startup binding incomplete')
        # The added PREPARE witness is independent of the unchanged32 calls below.
        try:
            result['prepare_delivery_actual_evidence']=actual_prepare_delivery_evidence(read,actual_config,graph_config,graph)
        except Exception as exc:
            result['prepare_delivery_actual_evidence']=dict(passed=False,
                error=type(exc).__name__+': '+str(exc),original32_predicates_unchanged=True,
                physics_advanced_by_reviewer=0,configured_only_is_not_acceptance=True)
        required_missing = any(x['required'] for x in result['missing']) or any(x['required'] for x in result['parse_errors'])
        check('required_evidence_complete', not required_missing, 'one or more required original records are missing/incomplete')
        expected_check_names=['actual_perception_candidate_loaded','actual_arrival_input_capture_dataset','actual_lossless_sensor_stream_codec','actual_completion_source_deadline_loop','actual_original_inactive_terminal_handoff', 'actual_actions_confirmed', 'actual_arm_lifecycle_handoff', 'actual_arrival_and_new_rgbd', 'actual_contact_tolerance_intersection', 'actual_dynamic_closure_finger_policy', 'actual_gripper_clock_handoff', 'actual_new_speed_parameter_binding', 'actual_quiesce_idle_drain_handoff', 'actual_transient_depth_receipts', 'actual_transient_depth_single_factor_binding', 'actual_world_loaded_closure', 'actual_world_steps', 'closed_plan_wire_integrity', 'complete_isolation_passed', 'actual_production_candidate_mapped_baseline_exercised', 'graph_completed_without_transport_failure', 'gripper_clock_correction_source_binding', 'no_lift_actual_owner_boundary', 'owned_sensor_durable_completion', 'paired_reference_write_barrier_exercised', 'post_commit_stationary_candidate', 'r5_capture_timing_evidence', 'r5_explicit_policy_and_fresh_qualification', 'required_evidence_complete', 'retained_speed_qualification_actual_binding', 'same_plan_registered_replanning_chain', 'world_worker_finalization_complete']
        if set(result['checks'])!=set(expected_check_names):
            raise ValueError('the required30original+1diagnostic+1callerbinding check set changed')
        result['expected_check_names']=expected_check_names
        physical_names=set(result['checks'])-{'actual_arrival_input_capture_dataset','actual_perception_candidate_loaded'}
        passed=len(physical_names)==30 and all(result['checks'][name] for name in physical_names)
        result.update(original30_checks_passed=passed,diagnostic_dataset_accepted=not diagnostic_errors,
            all32_evidence_checks_passed=passed and not diagnostic_errors and not caller_errors,
            caller_binding_accepted=not caller_errors,candidate_full_phase_passed=passed and not caller_errors,
            caller_behavior_evidence_complete=(not caller_behavior_errors
                and type(caller_behavior.get('observed_freeze_calls')) is int
                and caller_behavior['observed_freeze_calls']>0
                and caller_behavior.get('paired_freeze_count')==caller_behavior.get('retained_input_count')
                    ==caller_behavior.get('retained_return_count')==caller_behavior['observed_freeze_calls']
                and not caller_behavior.get('unpaired_inputs') and not caller_behavior.get('unpaired_returns')),
            common_face_identity_fallback_verified=False,
            diagnostic_acceptance_separate_from_physical_phase=True,whole_task_codec_or_observer_causal_speedup_claimed=False)
        result.update(simulation_phase_success=passed, full_task_passed=passed,
            classification='complete_supplemental_to_loaded_closure_phase_passed' if passed else
                'independent_phase_not_passed_or_incomplete',
            supplemental_motion_started=bool(accepted and arrivals))
        result['clock_publication_candidate_full_phase_passed']=(result['candidate_full_phase_passed']
            and result.get('clock_publication_binding',{}).get('passed') is True
            and result.get('retained_thread_switch_binding',{}).get('passed') is True)
        result['support_diagnostic_codec_contrast']=dict(
            passed=result['clock_publication_candidate_full_phase_passed'] and result.get('support_diagnostic_runtime_evidence',{}).get('passed') is True,
            baseline_review=PREVIOUS_REVIEW_REF,source_manifest=reference(MANIFEST),
            same_physical_parameters=True,configured_initial_scene_changed=True,observer_queue_changed=False,
            whole_task_causal_speedup_claimed=False,real_time_performance_accepted=False)
        result['prepare_delivery_candidate_full_phase_passed']=(
            result['support_diagnostic_codec_contrast']['passed']
            and result['prepare_delivery_actual_evidence'].get('passed') is True)
        result['prepare_delivery_genuine_lag_repair_full_phase_demonstrated']=(
            result['prepare_delivery_candidate_full_phase_passed']
            and result['prepare_delivery_actual_evidence'].get('genuine_delivery_lag_repair_triggered') is True)
        result['prepare_delivery_reviewer_derivation']=dict(
            original_reviewer=reference(W/'.runtime/simulation_resume_r1017/review_support_diagnostic_full_r1600.py'),
            original_check_count=32,original_check_call_asts_unchanged=True,
            historical_support_source_manifest=reference(PREPARE_PREDECESSOR),current_runtime_source_manifest=reference(MANIFEST),
            actual_clock_same_code_clone=(actual_clock_publication_binding.__code__ is _historical_actual_clock_publication_binding.__code__),
            actual_codec_same_code_clone=(actual_codec_evidence.__code__ is _historical_actual_codec_evidence.__code__),
            historical_helper_globals_mutated=False,old_audits_rewritten=False)
    except Exception as exc:
        result['review_error'] = dict(type=type(exc).__name__, message=str(exc))
        result['classification'] = 'independent_phase_review_incomplete'
        result['simulation_phase_success'] = result['full_task_passed'] = False
    finally:
        task_at_cleanup = unit_info(TASK); result['task_at_cleanup'] = task_at_cleanup
        owned = [(RENDER_UNIT, 'simulation_validation.render_broker', RENDER/'session.json'),
                 (DISPATCH, 'simulation_validation.gpu_registration_dispatch', LINK/'session.json'),
                 (BROKER, 'simulation_validation.gpu_broker', LINK/'session.json')]
        cleanup = ([close_render_reviewed()]+[close_exact(unit, module, session) for unit, module, session in owned[1:]]
            if inactive(task_at_cleanup) else [dict(unit=unit, attempted=False,
                error='task is no longer inactive; owned data service left untouched', after=unit_info(unit))
                for unit, _, _ in owned])
        result['cleanup'] = cleanup
        result['cleanup_complete'] = all(not row.get('error') and inactive(row['after']) for row in cleanup)
        result.update(display_before=display_before, display_after=unit_info(DISPLAY),
            resident_display_untouched=True, load_unit_observation_only=dict(not_configured_in_review=True),
            missing_original_results_fabricated=False)
        write_new(out/'results.json', result)
        (out/'reviewer.py').write_bytes(Path(__file__).read_bytes())
        storage.validate(out, expected=binding)
    print(json.dumps(dict(output=str(out), classification=result['classification'],
        simulation_phase_success=result['simulation_phase_success'], physical_steps=result.get('physical_steps'),
        reasons=result['reasons'], cleanup_complete=result['cleanup_complete']), ensure_ascii=False))
    return 0 if result['cleanup_complete'] and not result.get('review_error') else 2


if __name__ == '__main__':
    raise SystemExit(main())
