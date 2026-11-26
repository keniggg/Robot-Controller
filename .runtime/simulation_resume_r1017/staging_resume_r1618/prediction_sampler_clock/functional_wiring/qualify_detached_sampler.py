"""Plan, or execute one isolated qualification of the detached sampler clock."""
import argparse
import copy
import json
from pathlib import Path
import shutil
import subprocess
import sys
import time

W = Path(__file__).resolve().parents[5]
D = Path(__file__).resolve().parent
C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
CPUS = [8, 9]
ROLES = ['positive', 'repeat', 'collision_negative', 'contact_negative']
PROBES = ['stale', 'future', 'source_invalid']
SAMPLER = 'actual_detached_prediction_steps'
CONTACTS = ('approach', 'grasp')
sys.path.insert(0, str(W))
from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.isolation import _storage, run_isolated
from simulation_validation.batch import resources


def read(ref):
    return json.loads(checked_path(ref).read_bytes())


def physical_cases(qualification):
    rows = []
    for case in qualification['cases']:
        report = read(case['result'])
        rows.append(dict(role=case['role'], request_sha256=report['request']['sha256'],
            steps=report['prediction_mj_step_calls'], final_state_sha256=report['final_state_sha256'],
            physical_trace_sha256=case['physical_trace_sha256'], phase_ok=report['response']['phase_ok'],
            failure_code=report['response']['failure_code']))
        if report['response']['phase_ok']:
            assert report['response']['hardware_connected'] is False
            assert report['response']['lift_tested'] is False
            assert report['response']['full_task_success'] is None
    return rows


def qualifying_sampler_observations(qualification):
    observations = {}
    for case in qualification['cases']:
        role = case['role']
        if role == 'collision_negative':
            continue
        report = read(case['result'])
        horizon = report['response']['physics']['simulation_horizon']
        rows = [row for row in horizon['segments'] if row['name'] in CONTACTS]
        assert tuple(row['name'] for row in rows) == CONTACTS
        observed = {}
        for row in rows:
            phase = row['name']
            sampler = row['reference']['stable_capture']['original_bounded_sampler']
            assert sampler['passed'] is True and sampler['original_function_code_reused'] is True
            assert sampler['original_stationary_guard_unchanged'] is True
            assert sampler['sampling_deadline_clock'] == SAMPLER
            assert sampler['independent_rollout_wall_and_cancel_checks_retained'] is True
            assert sampler['original_sampling_budget_sec'] == sampler['simulation_horizon_sec'] == 2.
            assert sampler['explicit_host_sleep_sec'] == 0. and 'wall_budget_sec' not in sampler
            hold = next(s for s in horizon['segments'] if s['name'] == phase+'_reference_hold')
            actual_hold_steps = sampler['end_step']-sampler['start_step']
            assert actual_hold_steps == hold['completed_steps'] and 0 < actual_hold_steps <= hold['limit_steps']
            assert 0. < sampler['simulation_wait_sec'] <= 2.+1e-9 and sampler['wall_sec'] >= 0.
            observed[phase] = dict(steps=actual_hold_steps, simulation_wait_sec=sampler['simulation_wait_sec'],
                measured_wall_sec=sampler['wall_sec'], deadline_clock=SAMPLER)
        observations[role] = observed
    return observations


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=('plan', 'run'), nargs='?', default='plan')
    parser.add_argument('--expected-preparation-sha256', required=True)
    parser.add_argument('--source-manifest', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()

    prep_ref = reference(D/'PREPARATION.json')
    assert prep_ref['sha256'] == args.expected_preparation_sha256
    prep = read(prep_ref)
    assert reference(__file__) == prep['helper']
    baseline = read(prep['baseline_source_manifest'])
    derivative = copy.deepcopy(baseline)
    old_q = read(prep['archived_qualification'])
    expected_binding = copy.deepcopy(old_q['binding'])
    for change in prep['source_changes']:
        before = checked_path(change['before_archive'])
        after = checked_path(change['after_archive'])
        target = str(W/'simulation_validation'/before.name)
        assert target == change['canonical_path'] and before.name == after.name
        assert baseline['canonical_source_sha256'][target] == expected_binding['sources'][target] == change['before_archive']['sha256']
        derivative['canonical_source_sha256'][target] = expected_binding['sources'][target] = change['after_archive']['sha256']
    expected_binding['stationary_sampler_clock_policy'] = SAMPLER
    assert prep['planned_binding'] == expected_binding
    assert read(prep['planned_source_manifest']) == derivative
    historical = read(prep['archived_criteria'])
    assert historical['argv'][:3] == ['-m', 'simulation_validation.closure_phase', 'qualify']
    assert historical['cpus'] == CPUS and historical['original_prediction_wall_budget_sec'] == 40.
    assert historical['argv'][historical['argv'].index('--timeout-sec')+1] == '40'
    assert historical['argv'][historical['argv'].index('--contact-reference-policy')+1] == 'source_following_contact_closure_v1'
    refs = dict(historical['immutable_request_refs'], **{'--parameter-record':historical['parameter_record']})
    for flag, ref in refs.items():
        assert checked_path(ref) == Path(historical['argv'][historical['argv'].index(flag)+1])
    argv = historical['argv'] + ['--stationary-sampler-clock-policy', SAMPLER]
    assert argv == prep['argv']
    comparison = read(prep['sampler_component_child_result'])
    assert comparison['passed'] and comparison['recorded_input_replay'] and comparison['physical_steps'] == 0
    attestation = read(prep['sampler_component_host_attestation'])
    assert attestation['attested'] is True and attestation['exit_code'] == 0 and not attestation['component_reexecuted']
    proof = read(attestation['proof'])
    assert proof['historical_child_comparison'] == prep['sampler_component_child_result']
    assert proof['at_execution']['six_recorded_input_cases_passed'] is True
    component_manifest = read(proof['current_manifest'])
    component_sources = component_manifest['canonical_source_sha256']
    assert proof['current_manifest_sha256_matches'] == len(component_sources)
    assert all(component_sources.get(path) == sha for path, sha in baseline['canonical_source_sha256'].items())
    assert {key: value for key, value in component_manifest.items() if key != 'canonical_source_sha256'} == {
        key: value for key, value in baseline.items() if key != 'canonical_source_sha256'}
    assert checked_path(prep['sampler_component_candidate']).read_bytes() == (D/'after/prediction_feedback.py').read_bytes()
    assert component_sources[prep['sampler_component_candidate']['path']] == prep['sampler_component_candidate']['sha256']
    previous = read(prep['prior_full_task_review'])
    assert previous['cleanup_complete'] is True
    assert previous['simulation_phase_success'] is False
    if args.operation == 'plan':
        print(json.dumps(dict(preparation=prep_ref, argv=argv, cpus=CPUS,
            unchanged_prediction_wall_budget_sec=40., outer_timeout_sec=300,
            expected_binding=expected_binding, standalone_qualification_cases=ROLES+PROBES,
            start_physics=False),ensure_ascii=False,indent=2))
        return 0

    assert args.source_manifest and args.output
    control_path = C/'checkpoint/PAUSED.json'
    control_ref = reference(control_path)
    control = read(control_ref)
    assert control['user_paused'] is False and control['active_resume_authorization'] == prep['authorization']
    manifest_ref = reference(args.source_manifest)
    assert manifest_ref['sha256'] == prep['planned_source_manifest']['sha256'] and read(manifest_ref) == derivative
    for path, sha in derivative['canonical_source_sha256'].items():
        checked_path(dict(path=path, sha256=sha))
    for path, sha in expected_binding['sources'].items():
        checked_path(dict(path=path, sha256=sha))
    out = args.output
    assert out.is_absolute() and out.resolve() == out and out.parent == C and not out.exists()
    storage, binding = _storage(out,'ssd')
    assert binding['filesystem_uuid'] == '32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
    assert binding == read(prep['authorization'])['storage_binding']
    assert shutil.disk_usage(C).free >= 2*1024**3
    resource = resources()
    assert resource['memory']['MemAvailable'] > 6*1024**3
    assert resource['cpu_quota_us'] in (None, '-1') and set(CPUS) <= set(resource['affinity'])
    out.mkdir()
    criteria = write_new(out/'criteria.json',dict(schema=1,preparation=prep_ref,source_manifest=manifest_ref,
        pause_control=control_ref,authorization=prep['authorization'],storage_binding=binding,resources=resource,argv=argv,cpus=CPUS,
        fresh_detached_cases=ROLES,fresh_protocol_cases=PROBES,immutable_request_refs=refs,
        original_prediction_wall_budget_sec=40.,outer_timeout_sec=300,expected_binding=expected_binding,
        maximum_entries=1,automatic_retry=False,world_task_started=False,lift_tested=False,
        hardware_connected=False,realtime_accepted=False))
    result=dict(schema=1,accepted=False,criteria=criteria,source_manifest=manifest_ref,
        prior_qualification_reused=False,world_task_started=False,hardware_connected=False,
        lift_tested=False,full_task_success=None,real_time_performance_accepted=False,automatic_retry=False)
    began=time.monotonic()
    run = out/'qualification'
    try:
        assert reference(control_path) == control_ref
        iso=run_isolated(run,args.source_manifest,argv,cpus=CPUS,timeout_sec=300.)
        result['isolation']=reference(run/'isolation_result.json')
        q_ref=reference(run/'qualification.json')
        result['qualification']=q_ref
        q=read(q_ref)
        result['checks']=q.get('checks')
        result['fresh_case_count']=len(q.get('cases',[]))+len(q.get('protocol_negatives',[]))
        assert iso['passed'] and q['qualified'] is True and q['binding']==expected_binding
        audits=[json.loads(path.read_bytes()) for path in run.glob('imports.*.json')]
        assert len(audits) == iso['imported_source_audits'] > 0
        actual={entry['path']:entry['sha256'] for audit in audits for entry in audit['sources']}
        assert all(actual.get(change['canonical_path'])==change['after_archive']['sha256'] for change in prep['source_changes'])
        cases=physical_cases(q)
        result['fresh_detached_cases']=cases
        assert [case['role'] for case in cases]==ROLES
        result['archived_physics_equal']=cases==prep['archived_physical_cases']
        assert result['archived_physics_equal'], 'physical contrast differs from retained nominal control'
        result['sampler_observations']=qualifying_sampler_observations(q)
        assert [probe['role'] for probe in q['protocol_negatives']]==PROBES
        assert all(read(probe['result'])['prediction_mj_step_calls']==0 for probe in q['protocol_negatives'])
        assert reference(control_path) == control_ref
        seal=subprocess.run([sys.executable,'-B','-m','simulation_validation.closure_phase','seal',
            '--run-directory',str(run)],cwd=W,capture_output=True,text=True,timeout=60.)
        write_new(out/'seal_receipt.json',dict(returncode=seal.returncode,stdout=seal.stdout,stderr=seal.stderr))
        assert seal.returncode==0
        result['accepted_qualification']=reference(run/'accepted_phase_qualification.json')
        result['accepted']=True
    except Exception as exc:
        result['error']=dict(type=type(exc).__name__,message=str(exc))
    finally:
        result['wall_sec']=time.monotonic()-began
        storage.validate(out,expected=binding)
        write_new(out/'results.json',result)
    print(json.dumps({key:result.get(key) for key in ('accepted','fresh_case_count','wall_sec','error')}))
    return 0 if result['accepted'] else 2


if __name__=='__main__':
    raise SystemExit(main())
