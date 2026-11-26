"""Collect only the frozen-input evidence and read-only worker dependencies."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import shutil

V=Path('/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions')
A=V/'SIM-VT-COLLISION-ALIGN-01_20261120T033747Z_3443d1'
S=V/'SIM-VT-SETTLE-03_20261119T161332Z_970a5b'
B=V/'SIM-VT-STATE-BRIDGE-02_20261120T021941Z_afe7f6'


def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
    return h.hexdigest()


def read(p):return json.loads(p.read_bytes())


def put(p,x):
    with p.open('x',encoding='utf-8') as f:f.write(json.dumps(x,ensure_ascii=False,indent=2,allow_nan=False)+'\n')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--stage',type=Path,required=True);p.add_argument('--dest',type=Path,required=True)
    a=p.parse_args(); stage=a.stage.resolve();dest=a.dest
    assert dest.parent==V and dest.name.startswith('SIM-VT-CONTROL-HANDOFF-01_')
    pins={}
    for b in (A,S,B):
        for line in (b/'SHA256SUMS').read_text().splitlines():
            k,n=line.split(maxsplit=1);pins[b/n]=k
    ledger={}
    def own(src,rel):
        h=pins[src]; assert sha(src)==h, str(src)
        dst=stage/rel;dst.parent.mkdir(parents=True,exist_ok=True)
        with dst.open('xb') as f,src.open('rb') as g:shutil.copyfileobj(g,f)
        assert sha(dst)==h
        ledger[rel]=dict(path=str(src),sha256=h)
    for item in (A/'models/frozen_scene').rglob('*'):
        if item.is_file():own(item,item.relative_to(A).as_posix())
    for src,name in {
        'models/research/observed_state_measured_camera_collision.urdf':'models/research/observed_state_measured_camera_collision.urdf',
        'evidence/source_excerpt/native_srdf__alicia_d_descriptions.srdf':'models/research/alicia_original.srdf',
        'evidence/parent/settled_snapshot.json':'evidence/settled_snapshot.json',
        'evidence/parent/post_settle_revalidation.json':'evidence/post_settle_revalidation.json',
        'evidence/parent/bridge01_restore_identity.json':'evidence/bridge01_restore_identity.json',
        'evidence/parent/fixed_fixture_contract.json':'evidence/historical_fixture_contract.json',
        'configs/observed_scene.json':'evidence/frozen_observed_scene.json',
        'results/native_static_fcl_verdict.json':'evidence/align_fcl_prior_verdict.json',
        'results/native_fcl_independent_audit.json':'evidence/align_fcl_independent_audit.json',
        'collision_geometry/compiled_collision_receipt.json':'evidence/compiled_collision_receipt.json',
        'fk/fk_mesh_crosscheck.json':'evidence/align_fk_baseline.json',
        'manifest.json':'evidence/align_manifest.json',
        'source/make_windows_handoff.py':'source/make_windows_handoff.py',
    }.items():own(A/src,name)
    for src in ('同状态原生FCL结果','后续规划准入','MoveIt研究碰撞模型生成'):
        key=f'SIM-VT-COLLISION-ALIGN-01_{src}.md'
        own(A/'reports'/key,'evidence/parent_reports/'+key)
    for src,name in {
        'configs/settling_policy.json':'evidence/settling_policy.json',
        'configs/geometry_envelope.json':'evidence/geometry_envelope.json',
        'characterization/physical/trajectory.jsonl':'evidence/settle03_trajectory.jsonl',
        'characterization/physical/settling_result.json':'evidence/settle03_result.json',
        'characterization/restore/isolation_result.json':'evidence/settle03_restore_isolation.json',
        'characterization/restore/post_settle_revalidation.json':'evidence/settle03_restore_independent_link.json',
        'characterization/restore/command.json':'evidence/settle03_restore_command.json',
    }.items():own(S/src,name)
    for src in ('MoveIt双指真实状态表达验证','双指命令与实测状态接口分离','只读状态模型及几何一致性'):
        key=f'SIM-VT-STATE-BRIDGE-02_{src}.md'
        own(B/'reports'/key,'evidence/parent_reports/'+key)
    put(stage/'audit/locked_inputs.json',ledger)
    runtime=stage/'source/worktree/.runtime/experiment_storage.json'
    s=read(S/'source/worktree/.runtime/experiment_storage.json')
    s['backends']['ssd'].update(experiment_root=str(dest),archive_root=str(dest/'archive_placeholder'),
          ros_log_root=str(dest/'ros'),maintenance_root=str(dest/'raw'))
    put(runtime,s)
    put(stage/'configs/runtime_budget.json',dict(cpus=[0,1],isolation_timeout_sec=120,
        run_count_max=1, max_step_count=1000, physics_dt_s=.002,
        current_scope='isolated research restoration and fixed-reference hold only'))
    source=read(stage/'evidence/settled_snapshot.json'); resolved=read(stage/'evidence/bridge01_restore_identity.json')
    bind=read(stage/'evidence/align_fcl_prior_verdict.json')
    assert bind['status']=='SAME_STATE_NATIVE_FCL_PASS' and bind['exact_observed_state']
    assert source['state']==resolved['source_integrated_state']==resolved['post_forward_integrated_state']
    assert source['ctrl']==resolved['persistent_state']['ctrl']
    out=[]
    for n,r in resolved['robot_joints'].items():
        actual=source['qpos'][r['qpos_address']];spd=source['qvel'][r['qvel_address']];ctrl=source['ctrl'][r['actuator_id']]
        hardware_domain=r['joint_range']; reference_domain=r['actuator_ctrl_range']
        assert (r['qpos'],r['qvel'],r['ctrl'])==(actual,spd,ctrl)
        assert hardware_domain[0]<=actual<=hardware_domain[1] and reference_domain[0]<=ctrl<=reference_domain[1]
        out.append(dict(joint=n,unit=r['unit'],velocity_unit=r['unit']+'/s',
             qpos_address=r['qpos_address'],qvel_address=r['qvel_address'],actuator_id=r['actuator_id'],
             actual_position=actual,actual_velocity=spd,control_ref=ctrl,actual_minus_ref=actual-ctrl,
             command_min=reference_domain[0],command_max=reference_domain[1],
             mechanical_min=hardware_domain[0],mechanical_max=hardware_domain[1],
             both_in_their_domains=True))
    with (stage/'results/source_state_reference_channels.csv').open('x',encoding='utf-8',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(out[0]));w.writeheader();w.writerows(out)
    put(stage/'results/source_state_reference_audit.json',dict(
        status='SOURCE_INTERFACE_READY_FOR_ISOLATED_RESTORE',
        source_run_id=source['source_run_id'],source_group_id=source['source_group_id'],source_step=source['source_step'],
        source_time_s=source['source_simulated_seconds'],controls_legal=all(x['both_in_their_domains'] for x in out),
        actual_gripper_residual_m=sum(x['actual_position'] for x in out if x['unit']=='m'),
        max_sample_arm_speed_rad_s=max(abs(x['actual_velocity']) for x in out if x['unit']=='rad'),
        kinematic_model_group='alicia (six arm joints), fingers independent of trajectory variables',
        channels=out, qpos=source['qpos'],qvel=source['qvel'],ctrl=source['ctrl'],full_integration_state=source['state']))
if __name__=='__main__':main()
