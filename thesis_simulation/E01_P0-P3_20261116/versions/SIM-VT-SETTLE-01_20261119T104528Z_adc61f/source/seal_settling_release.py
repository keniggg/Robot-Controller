"""Verify source, real step records and declared stop, then seal the release."""
import hashlib
import json
from datetime import datetime, timezone
from pathlib import Path
import csv


ROOT=Path(__file__).resolve().parents[1]
PREP='settling/preparation'


def read(path):
    return json.loads((ROOT/path).read_text())


def digest(path):
    sha=hashlib.sha256()
    with Path(path).open('rb') as stream:
        for data in iter(lambda:stream.read(1024*1024),b''):
            sha.update(data)
    return sha.hexdigest()


def ref(path):
    return dict(path=path,sha256=digest(ROOT/path))


def verified(source):
    path=Path(source['path'])
    if digest(path)!=source['sha256']:
        raise ValueError('source hash differs: '+str(path))
    return path


def write(path,data):
    with (ROOT/path).open('x',encoding='utf-8') as stream:
        json.dump(data,stream,ensure_ascii=False,indent=2)
        stream.write('\n')


def main():
    policy=read('configs/settling_policy.json')
    result=read(PREP+'/settling_result.json')
    trace=[json.loads(l) for l in (ROOT/PREP/'trajectory.jsonl').read_text().splitlines()]
    recorded=read(PREP+'/research_carton_initial.json')
    actual_isolation=read(PREP+'/isolation_result.json')
    rejected=result['guard_failure']
    last=trace[-1]
    prior={key:verified(policy[key]) for key in ('fixture','model','scene','initial_scene',
        'parent_guard','parent_worker','FCL_positive_original','prior_physical_rejection')}
    last_snapshot=read(PREP+'/unqualified_last_state.json')
    assert recorded['reason']=='RESEARCH_CARTON_INITIAL_TARGET_SUPPORT_MISSING'
    assert result['passed'] is False and rejected=='SETTLING_TARGET_MOVEMENT_OUT_OF_BOUND'
    assert result['steps']==17 and [x['step'] for x in trace]==list(range(18))
    assert trace[0]['active_support'] is False and trace[0]['support_contacts']==[]
    assert all(r['actuator_position_reference']==trace[0]['actuator_position_reference'] for r in trace)
    assert all(not r['unexpected_pairs'] and not any(r['warning_counts']) and r['model_sha256']==policy['model']['sha256'] for r in trace)
    assert all(r['active_support'] and len(r['support_contacts'])==4
        and all({p['geom1'],p['geom2']}=={21,23} and p['active'] and p['efc_address']>=0 and p['support_force_up_n']>0.
                for p in r['support_contacts']) for r in trace[1:])
    assert last['position_displacement_m']>policy['maximum_position_displacement_m']
    assert last['guard_failure']==rejected and last_snapshot['passed'] is False
    assert result['terminal_stable_samples']==0 and all(not r['stable_sample'] for r in trace)
    assert actual_isolation['returncode']==1 and actual_isolation['sandbox']['private_namespace_verified']
    assert not actual_isolation['source_changed'] and not actual_isolation['boundary_attempts']
    assert not actual_isolation['import_violations'] and actual_isolation['seccomp']['network_syscalls_permitted'] is False
    assert not (ROOT/PREP/'physically_settled_initial_state.json').exists()
    assert not (ROOT/'settling/reconstructed').exists() and not list((ROOT/'runs').rglob('measurement_release.json'))
    assert not list((ROOT/'runs').rglob('trajectory.jsonl'))
    assert digest(ROOT/PREP/'scene/model.xml')==policy['model']['sha256']
    assert digest(ROOT/'source/worktree/simulation_validation/research_carton_scene.py')==policy['parent_guard']['sha256']
    manifest=read('audit/execution_source_manifest.json')
    assert all(digest(p)==h for p,h in manifest['new_source_sha256'].items())

    stamp=datetime.now(timezone.utc)
    contract=json.loads(prior['fixture'].read_text())
    deadline=datetime.fromisoformat(contract['expires_utc'].replace('Z','+00:00'))
    plan=json.loads(prior['FCL_positive_original'].read_text())
    assert plan['passed'] and plan['model_sha256']==policy['model']['sha256'] and plan['fixture']==policy['fixture']
    queries=verified(plan['native_queries'])
    first=json.loads(queries.read_text().splitlines()[0])
    assert first['result']['start_valid'] is True and first['result']['fixed_fixture_pair_applied'] is True
    write('audit/fixture_identity.json',dict(read_only=True,fixture=policy['fixture'],model=policy['model'],
          scene=policy['scene'],initial_scene=policy['initial_scene'],archived_FCL_success=policy['FCL_positive_original'],
          archived_fcl_request_log=plan['native_queries'],contract_unexpired_at_readback=stamp<deadline,
          contract_readback_utc=stamp.isoformat(), expires_utc=contract['expires_utc'],
          scope='original declared state only; no new initial-state FCL query because settling failed',
          measured_settled_initial_admitted=False, runtime_new_fcl_queries=0))
    state=dict(status='STOPPED_AT_P2_SETTLING_BLOCKED',preparation_authored=True,preparation_runs=1,
               preparation_mj_steps=result['steps'],preparation_simulated_seconds=last['simulated_seconds'],
               first_active_step=1,active_support_steps=result['active_support_steps'],
               guard_reason=rejected,original_restored_guard_recheck_executed=False,
               native_fcl_revalidation_of_settled_state=False,physical_settled_initial_produced=False,
               original_guard_source_unchanged=True,formal_pilot_trials=0,formal_pilot_mj_steps=0,
               new_rgbd_captures=0,new_renders=0,new_tactile_samples=0,online_deliveries=0,
               hardware_connections=0,new_YOLO_calls=0,new_blind_sources=0,T1_T6_started=0,
               M0_M6='HOLD',C0_C4_started=0,Q1_modified=False,automatic_retry=False,
               original_fcl_scope='frozen original carton pose only',sealed_utc=stamp.isoformat())
    write('runs/status.json',state)
    decisions=[
        ('SETTLING_PREPARATION','PASS',PREP+'/trajectory.jsonl'),
        ('ACTIVE_SUPPORT_CONTACT','PASS',PREP+'/settling_result.json'),
        ('STATIONARY_SUPPORT','BLOCKED',PREP+'/unqualified_last_state.json'),
        ('INITIAL_STATE_RECONSTRUCTION','BLOCKED','reports/SIM-VT-SETTLE-01_原守卫恢复验证.md'),
        ('ORIGINAL_GUARD_REVALIDATION','BLOCKED','reports/SIM-VT-SETTLE-01_原守卫恢复验证.md'),
        ('NATIVE_STATIC_HOLD_PILOT','BLOCKED','runs/status.json'),
        ('RGBD_CAPTURE','BLOCKED','runs/status.json'),
        ('TACTILE_CAPTURE','BLOCKED','runs/status.json'),
        ('ONLINE_DELIVERY_READINESS','BLOCKED','runs/status.json')]
    outcomes={key:dict(status=status,evidence=ref(path)) for key,status,path in decisions}
    write('results/acceptance.json',outcomes)
    with (ROOT/'audit/decision_log.jsonl').open('x',encoding='utf-8') as stream:
        for key,status,path in decisions:
            stream.write(json.dumps(dict(item=key,status=status,evidence=ref(path),utc=stamp.isoformat()),
                                    ensure_ascii=False)+'\n')
    tracks=[
        (PREP+'/trajectory.jsonl','source/worktree/simulation_validation/research_carton_settling.py','configs/settling_policy.json'),
        (PREP+'/unqualified_last_state.json','source/worktree/simulation_validation/research_carton_settling.py',PREP+'/trajectory.jsonl'),
        (PREP+'/settling_result.json','source/worktree/simulation_validation/research_carton_settling.py',PREP+'/trajectory.jsonl'),
        ('figures/figure_manifest.json','source/plot_settling.py',PREP+'/trajectory.jsonl')]
    with (ROOT/'data_lineage.csv').open('x',encoding='utf-8',newline='') as stream:
        writer=csv.writer(stream)
        writer.writerow(['artifact','sha256','source','source_sha256','input','input_sha256'])
        for row in tracks:
            writer.writerow([item for path in row for item in (path,digest(ROOT/path))])
    write('experiment_manifest.json',dict(schema=1,task=ROOT.name,state=state,acceptance=outcomes,
        preparation=ref(PREP+'/settling_result.json'),policy=ref('configs/settling_policy.json'),
        raw_trace=ref(PREP+'/trajectory.jsonl'),lineage=ref('data_lineage.csv'),
        sources=ref('audit/execution_source_manifest.json'),figures=ref('figures/figure_manifest.json'),
        decision_log=ref('audit/decision_log.jsonl')))
    files=sorted(p for p in ROOT.rglob('*') if p.is_file() and not p.is_symlink())
    with (ROOT/'SHA256SUMS').open('x',encoding='utf-8') as stream:
        for path in files:
            stream.write(f'{digest(path)}  {path.relative_to(ROOT)}\n')
    print(f'{len(files)} files sealed; {result["steps"]} real preparation steps; zero formal steps')


if __name__=='__main__':
    main()
