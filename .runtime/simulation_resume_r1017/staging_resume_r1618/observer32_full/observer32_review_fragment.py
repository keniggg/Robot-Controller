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
    plan_ref = reference(MASTER_PATH.parent/'source_transition.json')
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
