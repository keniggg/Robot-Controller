"""Run two finite, separate isolated diagnostics against exact archived inputs."""
import json
from pathlib import Path
import shutil
import sys
import time

WORKSPACE = Path(__file__).resolve().parents[3]
STAGE = Path(__file__).resolve().parent
sys.path[:0] = [str(WORKSPACE), str(STAGE.parent)]
from run_support_component_r1588 import audit
from simulation_validation.batch import resources
from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.isolation import _storage, run_isolated

CAMPAIGN = Path('/tmp/simulation_current_campaign_path').read_text().strip()
C = Path(CAMPAIGN)
CPUS = list(range(4, 12))


def bind(path, digest):
    value = dict(path=str(path), sha256=digest)
    checked_path(value)
    return value


def read(path):
    return json.loads(Path(path).read_bytes())


def sampler_settings():
    root = STAGE/'prediction_sampler_clock'
    runner = bind(root/'replay_sampler_clock.py','cf3c475bc2313bcf4e3ff93745a243b1bcad8ea8cd877914f619ad892d6b1737')
    candidate = bind(root/'prediction_feedback_candidate.py','b7caa76091bffb2fa389b5abc926834b1480083987230f87f5e20c4d8b5d2138')
    stable = C/'link_r1581/experiments/clock_full_r1583/physics/production_graph/twin_boundary/prediction_001'
    expired = C/'link_r1626/experiments/prepare_delivery_full_r1628/physics/production_graph/twin_boundary/prediction_001'
    def case(name, clock, *, delay=0., end=50061, first=49886, last=50061, error=None, outer=False):
        return dict(case=name, clock=clock, injected_wall_delay_sec=delay, first_step=first, last_step=last,
            expire_outer_watchdog=outer, expected_accepted=error is None, expected_error=error,
            expected_terminal_step=end)
    criteria = dict(candidate=candidate, source_step_windows=[[9249,10500],[49635,50061]],
        saved_prediction_trace=bind(stable/'steps.jsonl.gz','fb222607a2575e3823a1119b507696bfe9e877e633cc0fba8264506de2651f39'),
        historical_accept=bind(stable/'approach_stationary_sampling.json','e9814bc40d12ea5a64795e40d4273890b82b513bdbda54c8a3c52ae6296abb9a'),
        historical_sample=bind(stable/'approach_contact_reference.json','07bb7dad6ceb4b491dc9b254aa253daeace147c23fb90f0bf0ac824befe5579a'),
        historical_expired=bind(expired/'approach_stationary_sampling.json','88ae197fe1d0c7dbff4578e7b9721efd0ac9473e9c35700930bf4452b0148f3c'),
        parameter_record=bind(C/'simulation_speed_parameters_r1192/derived_parameters.json','d5a5bb408c3d9c2824f69ac1a1f7d620f947ea811d9a87ea9684c9dfb01c7802'),
        sole_factor='original sampler monotonic provider in diagnostic prediction only',
        cases=[case('wall_fast','wall'),case('prediction_fast','prediction'),
            case('wall_slow','wall',delay=3.,end=49911,error='sampling deadline expired during context validation'),
            case('prediction_slow','prediction',delay=3.),
            case('moving_negative','prediction',first=9500,last=10500,end=10500,error='FEEDBACK_UNAVAILABLE'),
            case('outer_watchdog_negative','prediction',end=49911,error='frozen prediction wall budget exhausted',outer=True)],
        real_mj_step_bound=0, recorded_input_replay_only=True)
    return runner, [candidate], criteria, [candidate, reference(WORKSPACE/'simulation_validation/prediction_feedback.py')]


def tail_settings():
    root = STAGE/'exact_tail_replay'
    old = bind(root/'replay_tail.py','f74cfc3c6f7dae363b2e5425d4e5bf1bc141f9e220a49803294fc787c955eec9')
    runner = bind(root/'replay_tail_json_normalized.py','c79a2a51f0bd1499578abc01a543f134c4a567834183c0b4441f3937be0c6ed9')
    prepared = bind(root/'criteria.json','1f83559b2c891dd8031ad7802698fc0211c83f2cb99e53ec87d7bba7f8e33a27')
    previous = reference(C/'exact_tail_replay_r1637/run/tail_replay_result.json')
    last = read(checked_path(previous))
    assert last['total_physical_steps'] == last['cases'][0]['exact_matched_steps'] == 2
    assert last['cases'][0]['final_contact_difference'] == dict(path='original_final_closure.classification.disallowed_contacts',
        reason='type', actual_type='tuple', expected_type='list')
    original = checked_path(old).read_bytes()
    expected = original.replace(b"            final_difference = exact(checks.last, final_original, 'original_final_closure')",
        b"            from simulation_validation.evidence import plain\n"
        b"            final_difference = exact(plain(checks.last), final_original, 'original_final_closure')")
    assert expected == checked_path(runner).read_bytes()
    refs = [prepared, bind(root/'R1583_rows.jsonl','f0e7e0cc88e17dee5a36a393344ce2e9cd65df3ce3a1376c63c3c429747de5c1'),
        bind(root/'R1628_rows.jsonl','0d70a970067fdf4e68a68d9199985a5cf9be49c5f4d916dc8368dae3b9c77998')]
    criteria = dict(preparation=prepared, retained_reference_steps=3, real_mj_step_bound=3,
        previous_reproduction=previous, sole_revision='match historical evidence serialization of final contact')
    return runner, refs, criteria, []


def main():
    base = bind(C/'source_manifest_r1621.json','69c45caeadb28d2c6f42e08c098932fd8bb7774c88549d0ac6f1de1eb3eeca12')
    prior = bind(C/'runtime_review_r1629/results.json','931645b6b936fe9c025eb98e100181e5c24d159f6b737d07bfd82d34c702995c')
    continuation = bind(C/'continue_r1618/authorization.json','7edae67752108516cd72a34f961ce541bd737a5ca09f3121ba2a6297f8f3b8a1')
    assert read(prior['path'])['cleanup_complete'] is True
    control = C/'checkpoint/PAUSED.json'
    for job in ('tail','sampler'):
        assert read(control)['user_paused'] is False
        manifest_data = read(base['path'])
        res = resources()
        assert set(CPUS) <= set(res['affinity']) and res['cpu_quota_us'] == '-1'
        assert res['memory']['MemAvailable'] > 4*1024**3
        assert shutil.disk_usage(C).free >= 6*1024**3
        name = 'exact_tail_replay_r1639' if job=='tail' else 'prediction_sampler_clock_r1640'
        out = C/name
        storage, binding = _storage(out,'ssd')
        assert binding == read(continuation['path'])['storage_binding']
        runner, additional, settings, expected = tail_settings() if job=='tail' else sampler_settings()
        if job == 'sampler':
            refused = C/'prediction_sampler_clock_r1638'
            assert refused.is_dir() and not list(refused.iterdir())
            storage.validate(refused, expected=binding)
            write_new(refused/'admission_failure.json',dict(schema=1, execution_started=False,
                reason='manual expected SHA string omitted three hex characters for historical sample; preflight stopped',
                checked_in_original_request=False, verified_corrected_historical_sample=settings['historical_sample'],
                physical_steps=0, hardware_connected=False, historical_evidence_modified=False))
            settings['previous_admission_failure'] = reference(refused/'admission_failure.json')
        for entry in [runner,*additional]:
            assert entry['path'] not in manifest_data['canonical_source_sha256']
            manifest_data['canonical_source_sha256'][entry['path']] = entry['sha256']
        seconds = 60 if job=='tail' else 90
        out.mkdir()
        manifest = out/'test_source_manifest.json'
        write_new(manifest,manifest_data)
        criteria = out/'criteria.json'
        write_new(criteria,dict(schema=1, **settings, baseline=base, previous_task=prior,
            continuation=continuation, storage_binding=binding, cpus=CPUS, maximum_workers=1,
            resources=res, timeout_sec=seconds, scope='isolated component, no live task',
            lift_tested=False, automatic_retry=False, hardware_connected=False))
        argv = [runner['path']]
        if job == 'tail':
            argv += ['--criteria', settings['preparation']['path'], '--output', str(out/'run')]
        else:
            argv += [str(criteria),reference(criteria)['sha256']]
        artifact = out/'run'/('tail_replay_result.json' if job=='tail' else 'comparison.json')
        started = time.monotonic()
        result = dict(schema=1, component=job, criteria=reference(criteria), passed=False,
            full_task_passed=False, lift_tested=False, hardware_connected=False)
        try:
            iso = run_isolated(out/'run',manifest,argv,cpus=CPUS,timeout_sec=seconds)
            result['isolation'] = reference(out/'run/isolation_result.json')
            result['component_artifact'] = reference(artifact)
            report = read(artifact)
            result['physical_steps'] = report.get('total_physical_steps', report.get('physical_steps'))
            result['component_failure'] = report.get('failure')
            if job=='tail':
                assert report['diagnostic_complete'] and report['baseline_reproduced'] and report['total_physical_steps']==3
                assert [row['exact_matched_steps'] for row in report['cases']] == [2,1]
            else:
                assert report['passed'] and report['exact_original_stationary_sample_preserved'] and report['physical_steps']==0
            result['execution'] = audit(out/'run',iso,reference(manifest),[runner,*expected])
            result['passed'] = True
        except Exception as error:
            result['failure'] = dict(type=type(error).__name__,message=str(error))
        finally:
            result['wall_sec'] = time.monotonic()-started
            storage.validate(out,expected=binding)
            write_new(out/'results.json',result)
            print(json.dumps({k:result.get(k) for k in ('component','passed','physical_steps','failure','component_failure','wall_sec')}),flush=True)


if __name__ == '__main__':
    main()
