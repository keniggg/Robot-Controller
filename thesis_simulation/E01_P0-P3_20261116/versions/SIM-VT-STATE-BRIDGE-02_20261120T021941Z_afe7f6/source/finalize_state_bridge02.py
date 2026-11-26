"""Seal actual static readback + geometry gate receipts, no experiment execution."""
import csv
import datetime
import hashlib
import json
import struct
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]


def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
    return h.hexdigest()


def read(rel):
    return json.loads((ROOT/rel).read_bytes())


def new(rel,v):
    with (ROOT/rel).open('x',encoding='utf-8') as a:
        a.write(json.dumps(v,ensure_ascii=False,indent=2,allow_nan=False)+'\n')


def ref(rel):
    p=ROOT/rel
    return dict(path=str(rel),bytes=p.stat().st_size,sha256=sha(p))


def verify(r):
    assert sha(ROOT/r['path'])==r['sha256'],r['path']


def bits(x):
    return struct.pack('<d',float(x))


def equal(x,y):
    return set(x)==set(y) and all(bits(x[k])==bits(y[k]) for k in x)


def status(s,reason,path):
    return dict(status=s,reason=reason,evidence=ref(path))


def main():
    original='runs/original_state_v3/native_stdout.json'
    observed='runs/observed_state/native_stdout.json'
    kinematics='runs/mujoco_kinematics/mujoco_kinematics.json'
    candidate='audit/current_fixture_candidate.json'
    fk='evaluation/fk_geometry_crosscheck.json'
    decision='evaluation/original_model_decision.json'
    geom=read(fk); fixture=read(candidate); p=read(decision)
    np=read(observed); nr=read(original); mj=read(kinematics)
    mu=read('configs/probe_observed_state.json')
    q=mu['joint_positions']
    for task in ('original_state_v3','observed_state','mujoco_kinematics'):
        d=read(f'runs/{task}/isolation_result.json')
        assert d['passed'] and d['sandbox']['private_namespace_verified'] and d['seccomp']['installed']
        assert not d['seccomp']['network_syscalls_permitted'] and not (d['source_changed'] or d['import_violations'] or d['boundary_attempts'])
    assert p['observed_variant_needed'] and not p['left_then_right_exact'] and not p['after_reapplying_right_exact']
    assert p['right_then_left_exact'] and not p['right_then_left_satisfies_mimic']
    assert np['exact_native_state']=='true' and np['left_then_right_satisfies_bounds']=='true' and np['model_left_is_mimic']=='false'
    assert equal(q,np['joint_readback']) and not equal(q,nr['joint_readback']) and np['moveit_version']=='1.1.16'
    assert np['mechanical_position_bounds']==nr['mechanical_position_bounds']
    # Unchanged collision meshes/shapes in the MoveIt model. World transforms
    # legitimately vary with raw versus coerced left joint representations.
    nk=np['collision_bodies']; ol=nr['collision_bodies']
    assert set(nk)==set(ol) and len(nk)==10
    for k in nk:
        assert len(nk[k])==len(ol[k])
        for a,b in zip(nk[k],ol[k]):
            assert {k:v for k,v in a.items() if k!='collision_world_transform'} == {
                    k:v for k,v in b.items() if k!='collision_world_transform'}
    assert int(np['fcl_invocation_count'])==int(nr['fcl_invocation_count'])==0
    for r in (np,nr):
        assert r['original_command_path_invoked']==r['motion_authority']==r['hardware_connected']==r['planned']=='false'
        assert int(r['integrations'])==int(r['actuator_target_writes'])==int(r['ctrl_writes'])==0
    for key in ('physics_steps','actuator_target_writes','data_ctrl_writes','contact_solve_calls','mj_forward_calls','hardware_connections'):
        assert mj[key]==0,key
    assert mj['exact_qpos_preserved'] and mj['fresh_ctrl_unchanged']
    assert geom['status']=='BLOCKED' and geom['stop_code']=='FROZEN_WRIST_COLLISION_GEOMETRY_MISMATCH'
    assert fixture['current_fixture_contract']=='NOT_ISSUED' and not fixture['collision_query_authority']
    verify(fixture['scene']); verify(fixture['request'])
    assert fixture['target']['z_actual_m']==.00588577111949851
    identity=read('audit/observed_model_identity.json')
    for k in ('model','original','srdf','actual_original_probe'):verify(identity[k])
    assert identity['mesh_edits']==0 and not identity['planning_authority']
    for root_input, origin in read('audit/locked_inputs.json').items():
        assert sha(ROOT/root_input)==origin['sha256'],root_input
    for h in ('original_state_v3','observed_state'):
        pr=read(f'runs/{h}/probe_receipt.json')
        assert pr['raw_sha256']==sha(ROOT/f'runs/{h}/native_stdout.json')
        assert pr['framed_stdout_sha256']==sha(ROOT/f'runs/{h}/native_stdout_raw.log')
    scope=dict(
        status='EXACT_OBSERVED_STATE_PASS__SAME_STATE_NATIVE_FCL_BLOCKED',
        source_run_id=mu['source_run_id'],source_step=mu['source_step'],simulation_time_s=mu['simulation_time'],
        native_version=np['moveit_version'],native_robot_state_readbacks=2,
        observed_joint_positions={k:float(v) for k,v in np['joint_readback'].items()},
        fcl_calls=0,fcl_contacts=None,fcl_clearance=None,applied_fixture_allowed_pairs=[],
        new_physics_steps=0,actuator_target_writes=0,data_ctrl_writes=0,hardware_connections=0,
        input_clamps=0,input_mimic_projections=0,original_model_mimic_coverage='temporary diagnostic state only',
        planning_calls=0,motion_authority=False,T1_T6='NOT_RUN',M0_M6='HOLD',C0_C4='NOT_RUN')
    new('evaluation/execution_scope.json',scope)
    rows=dict(
        COMMAND_STATE_SEMANTIC_SEPARATION=status('PASS','original command unchanged; audited independent measured input','reports/P0_命令目标与实测状态语义分离.md'),
        EXACT_BILATERAL_STATE_IMPORT=status('PASS','all eight binary64 positions exact in independent observed RobotState; satisfiesBounds(0)',observed),
        MOVEIT_MIMIC_REPRESENTATION=status('BLOCKED','the original model does not independently represent both measured fingers under mimic',decision),
        OBSERVED_STATE_ONLY_MODEL=status('PASS','mimic-only change, native original collision geometry and limits retained','audit/observed_model_identity.json'),
        FK_GEOMETRY_CROSSCHECK=status('BLOCKED','both fingers sourced to matching meshes; measured-camera Grasp_base differs',fk),
        CURRENT_FIXTURE_CONTRACT=status('BLOCKED','actual scene candidate prepared, no current fixture authority issued',candidate),
        SAME_STATE_NATIVE_FCL=status('BLOCKED','no matching collision geometry or current contract; FCL call count 0','evaluation/execution_scope.json'),
        NONZERO_MOTION_AUTHORITY=status('NOT_RUN','no planning, execution or grants requested','evaluation/execution_scope.json'))
    new('evaluation/acceptance.json',rows)
    g=[read('audit/fk_geometry_figure.json')]
    for group in g:
        group['source']=group['numerical_sources']+[ref(observed),ref(kinematics)]
    for group in g:
        for item in [*group['source'],*group['outputs'],group['generator']]:verify(item)
    new('figure_manifest.json',{'version':ROOT.name,'figures':g})
    with (ROOT/'data_lineage.csv').open('x',encoding='utf-8',newline='') as f:
        w=csv.writer(f); w.writerow(('artifact','sha256','input','input_sha256','generator','scope'))
        groups=[
          (original,['configs/probe_original_state.json','evidence/mapping_inputs/native_model.urdf','runtime/bin/observed_state_bridge_v2'],'source/run_native_state_probe_v3.py','actual read-only RobotState'),
          (observed,['configs/probe_observed_state.json','models/research/observed_state_only.urdf','runtime/bin/observed_state_bridge_v2'],'source/run_native_state_probe_v3.py','actual read-only RobotState'),
          (kinematics,['evidence/parent/settled_snapshot.json','models/frozen_scene/model.xml'],'source/read_mujoco_kinematics.py','exact observed qpos, kinematics only'),
          (fk,[observed,kinematics,'evidence/geometry_source/measured_camera_audit.json'],'source/compare_frozen_fk.py','same-state geometry comparison'),
          (candidate,['configs/observed_scene.json','evidence/parent/bridge01_restore_identity.json'],'source/prepare_current_fixture.py','inert candidate, no contract'),
          ('models/research/observed_state_only.urdf',[original,'evidence/mapping_inputs/native_model.urdf'],'source/qualify_original_and_make_variant_v3.py','mimic-only derivation')]
        for t in g:
            groups += [(o['path'],[z['path'] for z in t['source']],t['generator']['path'],'geometry diagnostic figure') for o in t['outputs']]
        for out,inputs,gen,about in groups:
            for one in inputs:w.writerow((out,ref(out)['sha256'],one,ref(one)['sha256'],gen,about))
    reports=[ref(p.relative_to(ROOT)) for p in sorted((ROOT/'reports').glob('*.md'))]
    assert len(reports)==7
    new('manifest.json',dict(version=ROOT.name,recorded_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
        parent='SIM-VT-STATE-BRIDGE-01_20261120T015318Z_72ccf9',state=scope,
        reports=reports,acceptance=ref('evaluation/acceptance.json'),figure_manifest=ref('figure_manifest.json'),
        lineage=ref('data_lineage.csv'),source_lock=ref('audit/locked_inputs.json'),
        windows_manual_handoff=dict(required_for_future_thesis_versions=True,folder='handoff',file_list='文件清单.csv',
            zip='Windows_手动交接_'+ROOT.name+'.zip',verification='ZIP校验.json')))
    new('tests/archive_invariant_check.json',dict(status='PASS',all_eight_observed_values_bit_exact=True,
        native_collision_model_local_shapes_preserved=10, no_contract_issued=True, fcl_called=False,
        supports_motion=False))


if __name__=='__main__':
    main()
