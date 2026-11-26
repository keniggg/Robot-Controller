"""Seal the verified native planning/physical guard boundary for FIXTURE-02."""
import csv
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path


ROOT=Path(__file__).resolve().parents[1]


def read(path):
    return json.loads((ROOT/path).read_text())


def digest(path):
    value=hashlib.sha256()
    with Path(path).open('rb') as stream:
        for chunk in iter(lambda:stream.read(1024*1024),b''):
            value.update(chunk)
    return value.hexdigest()


def ref(path):
    return dict(path=path,sha256=digest(ROOT/path))


def write(path, data):
    with (ROOT/path).open('x',encoding='utf-8') as stream:
        json.dump(data,stream,ensure_ascii=False,indent=2)
        stream.write('\n')


def main():
    test='tests/native_fcl_regression_v02'
    plan='plans/native_stationary'
    worker='models/worker_fixture_preflight'
    contract=read('configs/fixed_fixture_contract.json')
    contract_ref=ref('configs/fixed_fixture_contract.json')
    model=ref('models/fixture_scene/model.xml')
    tests=read(test+'/results.json')
    delta=read(test+'/acm_difference.json')
    planned=read(plan+'/results.json')
    phase=read(worker+'/research_carton_initial.json')
    physical=read('results/worktop_contact_zero_step.json')
    old=read('audit/support01_baseline/exact_replay.json')
    old_contacts=read('audit/support01_baseline/contact_coordinates.json')
    assert old['native_result']['start_valid'] is False and len(old_contacts['states'][0]['contacts'])==5
    assert model['sha256']==contract['model']['sha256']
    assert tests['fixture']['sha256']==contract_ref['sha256']==planned['fixture']['sha256']
    assert tests['model_sha256']==planned['model_sha256']==phase['model_sha256']==model['sha256']
    assert tests['passed'] and len(tests['tests'])==26 and all(x['passed'] for x in tests['tests'])
    assert delta['added']==[['base_link','observed_support']] and not delta['removed'] and delta['defaults_equal']
    assert planned['passed'] and read(plan+'/isolation_result.json')['passed']
    assert phase['reason']=='RESEARCH_CARTON_INITIAL_TARGET_SUPPORT_MISSING' and not phase['passed']
    assert phase['mj_step_calls']==physical['executed_mj_steps']==0 and not physical['mujo_actual_issued_contacts']
    assert not list((ROOT/'runs').rglob('trajectory.jsonl')) and not list((ROOT/'runs').rglob('measurement_release.json'))
    assert not (ROOT/'configs/pilot_admission.json').exists()
    manifest=read('audit/source_manifest_checks_v02.json')
    assert all(digest(p)==h for p,h in manifest['new_source_sha256'].items())
    fig=read('figures/figure_manifest.json')
    assert all(digest(ROOT/'figures'/p)==h for p,h in fig['products'].items())

    utc=datetime.now(timezone.utc).isoformat()
    state=dict(scope='one_candidate_static_observation_only',stopped_at='P4_PHYSICAL_INITIAL_SUPPORT_GUARD',
               native_plan_passed=True, native_plan_type='zero_displacement_and_zero_trajectory_time',
               controller_authorized=False, physical_support_guard=phase['reason'],
               model_sha256=model['sha256'], source_group_candidate=contract['source_group_id'],
               dynamic_trial_id=None, dynamic_trials=0,mj_step_calls=0,source_groups_admitted=0,
               cameras_captured=0,tactile_samples=0,online_delivery_samples=0, new_yolo_inferences=0,
               hardware_connections=0,t1_t6_runs=0,M0_M6='HOLD',automatic_retry=False,
               candidate_budget=dict(maximum_trials=1,sim_s=4.0,dt_s=.002,wall_s=45.0),sealed_utc=utc)
    write('runs/status.json',state)
    decisions=[
        ('FIXED_FIXTURE_CONTRACT','PASS','configs/fixed_fixture_contract.json'),
        ('FCL_COLLISION_REGRESSION','PASS',test+'/results.json'),
        ('NATIVE_PLANNING','PASS',plan+'/results.json'),
        ('EXECUTION_ADMISSION','BLOCKED',worker+'/research_carton_initial.json'),
        ('CARTON_DYNAMIC_PILOT','BLOCKED','runs/status.json'),
        ('RGBD_TACTILE_CAPTURE','BLOCKED','reports/SIM-VT-FIXTURE-02_carton动态先导.md'),
        ('ONLINE_DELIVERY','BLOCKED','reports/SIM-VT-FIXTURE-02_后续独立Q1测试准入.md')]
    accept={key:dict(status=status,evidence=ref(path)) for key,status,path in decisions}
    write('results/acceptance.json',accept)
    with (ROOT/'audit/decision_log.jsonl').open('x',encoding='utf-8') as stream:
        for item,status,path in decisions:
            stream.write(json.dumps(dict(item=item,status=status,receipt=ref(path),utc=utc),
                                    ensure_ascii=False)+'\n')
    with (ROOT/'tests/regression_summary.csv').open('x',encoding='utf-8',newline='') as stream:
        writer=csv.writer(stream)
        writer.writerow(['test','passed','retained_collision_pairs','original_or_contract_rejection'])
        for case in tests['tests']:
            received=case.get('received') or next((r.get('error') for r in case.get('results',[]) if 'error' in r),'')
            writer.writerow([case['test'],case['passed'],
                             json.dumps(case.get('actual_pairs',[]),ensure_ascii=False),received])
    records=[
        ('models/fixture_scene/model.xml','source/assemble_fixture.py','configs/fixed_fixture_contract.json'),
        (test+'/results.json','source/fixture_native_checks.py','tests/negative_presets.json'),
        (test+'/acm_difference.json','source/moveit_native_core_fixture.cpp','configs/scene.json'),
        (plan+'/results.json','source/fixture_native_checks.py',plan+'/native/queries.jsonl'),
        (worker+'/research_carton_initial.json','source/worktree/simulation_validation/a_physics_worker.py','configs/initial_scene.json'),
        ('results/worktop_contact_zero_step.json','source/recheck_worktop_contact.py',worker+'/research_carton_initial.json'),
        ('figures/figure_manifest.json','source/plot_fixture_scene.py','configs/scene.json')]
    with (ROOT/'data_lineage.csv').open('x',encoding='utf-8',newline='') as stream:
        writer=csv.writer(stream)
        writer.writerow(['artifact','sha256','source','source_sha256','input','input_sha256'])
        for row in records:
            writer.writerow([item for path in row for item in (path,digest(ROOT/path))])
    write('experiment_manifest.json',dict(schema=1,task=ROOT.name,state=state,acceptance=accept,
        contract=contract_ref,scene=ref('configs/scene.json'),model=model,
        source=ref('audit/source_manifest_checks_v02.json'), lineage=ref('data_lineage.csv'),
        decisions=ref('audit/decision_log.jsonl'),figures=ref('figures/figure_manifest.json')))
    files=sorted(p for p in ROOT.rglob('*') if p.is_file() and not p.is_symlink())
    with (ROOT/'SHA256SUMS').open('x',encoding='utf-8') as out:
        for path in files:
            out.write(f'{digest(path)}  {path.relative_to(ROOT)}\n')
    print(f'{len(files)} files verified and sealed; no dynamic trial')


if __name__=='__main__':
    main()
