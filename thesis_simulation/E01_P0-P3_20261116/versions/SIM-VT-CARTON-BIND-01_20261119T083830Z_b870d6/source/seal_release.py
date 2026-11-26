#!/usr/bin/env python3
"""Check actual admissions and seal one bounded carton connector study."""
import csv
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PRE = 'models/worker_preflight_03'


def read(name):
    return json.loads((ROOT/name).read_text())


def digest(path):
    sha = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            sha.update(block)
    return sha.hexdigest()


def evidence(name):
    return {'path': name, 'sha256': digest(ROOT/name)}


def write(name, item):
    with (ROOT/name).open('x', encoding='utf-8') as stream:
        json.dump(item, stream, ensure_ascii=False, indent=2)
        stream.write('\n')


def main():
    assembly = read(f'{PRE}/research_carton_model.json')
    initial = read(f'{PRE}/research_carton_initial.json')
    optics = read(f'{PRE}/camera_projection_check.json')
    isolated = read(f'{PRE}/isolation_result.json')
    native = read('plans/native_fcl_01/stationary_native_plan.json')
    pair_diag = read('plans/fcl_pair_diagnostic/diagnostic_provenance.json')
    independent = read('results/initial_independent_check.json')
    vision = read('results/static_vision/static_vision.json')
    exposure = read(f'{PRE}/rgbd/frames.jsonl')
    figures = read('figures/figure_manifest.json')
    model_path = f'{PRE}/scene/model.xml'
    model_sha = digest(ROOT/model_path)
    actual_pairs = {(row['first'], row['second']) for row in pair_diag['result_summary']['contacts']}
    tracked = read('audit/execution_source_manifest_v04.json')['research_overlay_sha256']
    for name, sha in tracked.items():
        if digest(Path(name)) != sha:
            raise ValueError(f'research source changed since isolation: {name}')
    assert (assembly['passed'] and assembly['bytes_match_frozen'] and
            assembly['generated_model']['sha256'] == model_sha and
            isolated['passed'] and initial['passed'] and initial['model_sha256'] == model_sha and
            initial['mj_step_calls'] == 0 and independent['status'] == 'STATIC_INITIAL_STATE_PASS' and
            independent['mj_step_calls'] == 0)
    assert (native['status'] == 'BLOCKED' and native['native_result']['valid'] is False and
            native['inputs']['model']['sha256'] == model_sha and native['motion_authorized'] is False and
            pair_diag['same_model']['sha256'] == model_sha and pair_diag['result_summary']['bounds'] == 'true' and
            actual_pairs == {('base_link','observed_support')})
    assert (optics['nominal_sensor_accepted'] is True and exposure['model_sha256'] == model_sha and
            exposure['physical_step'] == 0 and exposure['sensor_accepted_for_algorithm'] is True and
            vision['calls'] == 1 and vision['frozen_wrapper_accepted'] is False and
            vision['scene_model_sha256'] == model_sha and vision['actual_online_delivery_measured'] is False)
    assert digest(ROOT/figures['offline_initial_check']['path']) == figures['offline_initial_check']['sha256']
    for product, sha in figures['products'].items():
        assert digest(ROOT/'figures'/product) == sha
    assert not list((ROOT/'runs').rglob('measurement_release.json'))
    assert not list((ROOT/'runs').rglob('trajectory.jsonl'))
    assert not (ROOT/'configs/pilot_admission.json').exists()
    timestamp = datetime.now(timezone.utc).isoformat()
    state = dict(source_group_candidate=assembly['source_group_id'], study_scope='fixed_carton_private_stationary_component',
                 model_sha256=model_sha, dynamic_run_id=None, dynamic_trial_started=False,
                 dynamic_trials=0, mj_step_calls=0, static_native_worker_attempts=3,
                 native_plan_motion_generated=False, native_static_fcl_queries=1,
                 fcl_pair_diagnostic_queries=1, fcl_joint_bounds_pass=True,
                 pilot_admitted=False, observed_target_finger_contacts=None, new_tactile_samples=0,
                 new_independent_blind_source_groups=0, online_visual_delivery_measured=False,
                 rgbd_step_zero_exposures=1, new_offline_yolo_calls=1, new_tracking_updates=0,
                 new_q1_updates=0, hardware_connections=0, formal_m0_m6='HOLD',
                 historical_coobs_gate='BLOCKED_AT_GATE_1', t1_t6_started=0,
                 termination='P3_ORIGINAL_FCL_CHECK_BLOCKED', automatic_retry=False, sealed_utc=timestamp)
    write('runs/status.json', state)
    decision = [
        ('CARTON_MODEL_BINDING','PASS',f'{PRE}/research_carton_model.json'),
        ('CARTON_INITIAL_STATE','PASS',f'{PRE}/research_carton_initial.json'),
        ('NATIVE_PLANNING_AND_GUARDS','BLOCKED','plans/native_fcl_01/stationary_native_plan.json'),
        ('FCL_CONTACT_PAIRS','BASE_LINK_VS_SUPPORT','plans/fcl_pair_diagnostic/diagnostic_provenance.json'),
        ('NATIVE_DYNAMIC_PILOT','BLOCKED','runs/status.json'),
        ('RGBD_TACTILE_CAPTURE','PARTIAL','results/static_vision/static_vision.json'),
        ('ONLINE_DELIVERY_READINESS','BLOCKED','reports/SIM-VT-CARTON-BIND-01_RGBD与抽象触觉记录核查.md'),
        ('FORMAL_M0_M6','HOLD','reports/SIM-VT-CARTON-BIND-01_下一步独立Q1测试准入.md'),
    ]
    accept = {key: dict(status=status, evidence=evidence(path)) for key,status,path in decision}
    write('results/acceptance.json', accept)
    with (ROOT/'audit/decision_log.jsonl').open('x',encoding='utf-8') as stream:
        for key,status,path in decision:
            stream.write(json.dumps(dict(item=key,status=status,evidence=evidence(path),utc=timestamp),
                                    ensure_ascii=False)+'\n')
    linkage = [
        (model_path,'source/worktree/simulation_validation/research_carton_scene.py','configs/research_scene.json'),
        (f'{PRE}/research_carton_initial.json','source/worktree/simulation_validation/a_physics_worker.py','configs/initial_scene.json'),
        ('results/initial_independent_check.json','source/audit_carton_initial.py',model_path),
        ('plans/native_fcl_01/stationary_native_plan.json','source/worktree/simulation_validation/stationary_native_plan.py',model_path),
        ('plans/fcl_pair_diagnostic/diagnostic_provenance.json','source/fcl_pair_diagnostic.py','plans/native_fcl_01/stationary_native_plan.json'),
        (f'{PRE}/rgbd/frames.jsonl','source/worktree/simulation_validation/live_telemetry.py',model_path),
        ('results/static_vision/static_vision.json','source/check_static_vision.py',f'{PRE}/rgbd/frames.jsonl'),
        ('figures/figure_manifest.json','source/plot_initial_rgbd.py','results/initial_independent_check.json'),
    ]
    with (ROOT/'data_lineage.csv').open('x',encoding='utf-8',newline='') as stream:
        output = csv.writer(stream)
        output.writerow(['artifact','artifact_sha256','source_code','code_sha256','input','input_sha256'])
        for trio in linkage:
            output.writerow([item for path in trio for item in (path, digest(ROOT/path))])
    write('experiment_manifest.json', dict(schema=1,task=ROOT.name, generated_model=evidence(model_path),
          run_status=state, acceptance=accept, code=evidence('audit/execution_source_manifest_v04.json'),
          data_lineage=evidence('data_lineage.csv'), figures=evidence('figures/figure_manifest.json'),
          decision_log=evidence('audit/decision_log.jsonl'), references_policy='immutable archive links, no bulk copy'))
    paths = sorted(path for path in ROOT.rglob('*') if path.is_file() and not path.is_symlink())
    with (ROOT/'SHA256SUMS').open('x',encoding='utf-8') as stream:
        for path in paths:
            stream.write(f'{digest(path)}  {path.relative_to(ROOT)}\n')
    print(f'{len(paths)} locally archived hashes, model {model_sha}')


if __name__ == '__main__':
    main()
