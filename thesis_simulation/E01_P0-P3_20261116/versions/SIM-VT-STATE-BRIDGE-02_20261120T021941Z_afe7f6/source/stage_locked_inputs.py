"""Stage only byte-checked archived inputs needed by the static diagnostics."""
import argparse
import hashlib
import json
import shutil
from pathlib import Path

VERSIONS=Path('/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions')
B1=VERSIONS/'SIM-VT-STATE-BRIDGE-01_20261120T015318Z_72ccf9'
S3=VERSIONS/'SIM-VT-SETTLE-03_20261119T161332Z_970a5b'
FIX=VERSIONS/'SIM-VT-FIXTURE-02_20261119T095348Z_f41a80'


def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
    return h.hexdigest()


def write(p,v):
    with p.open('x',encoding='utf-8') as f:
        f.write(json.dumps(v,ensure_ascii=False,indent=2,allow_nan=False)+'\n')


def copy(root, dest):
    raw=json.loads((B1/'configs/restore_inputs_v3.json').read_bytes())
    seals={}
    for version in (B1,S3,FIX):
        seals.update({version/k.removeprefix('./') if hasattr(k,'removeprefix') else version/k.lstrip('./'):h
                      for h,k in (t.split(maxsplit=1) for t in (version/'SHA256SUMS').read_text().splitlines())})
    ledger={}
    def file(path, new):
        digest=seals[path]; assert sha(path)==digest, str(path)
        p=root/new
        p.parent.mkdir(parents=True,exist_ok=True)
        with p.open('xb') as target,path.open('rb') as original:
            shutil.copyfileobj(original,target)
        assert sha(p)==digest,new
        ledger[new]=dict(path=str(path),sha256=digest)
        return digest
    for p in [
        *[x['local_path'] for x in raw['assets']],raw['model']['local_path'],
        *[x['local_path'] for k,x in raw.items() if isinstance(x,dict) and k!='model'],
        'evidence/mapping_inputs/native_model.urdf','evidence/mapping_inputs/frozen_native_core.cpp',
        'evidence/source_excerpt/native_srdf__alicia_d_descriptions.srdf',
        'evidence/source_excerpt/original_native__moveit_native_core.cpp',
        'evidence/source_excerpt/native_moveit__native_moveit.py',
        'evidence/source_excerpt/native_commander__native_commander.py',
        'evidence/source_excerpt/a_model_semantics__a_model_semantics.py',
        'evidence/source_excerpt/dynamic_model__a_dynamic_model.py',
        'evidence/source_excerpt/original_mjcf_model_audit__model_audit.json',
        'evidence/source_excerpt/fixture_core_build__results.json',
        'evidence/source_excerpt/native_provenance__provenance.json',
        'evidence/source_excerpt/native_ready__startup_readiness.json',
        'evaluation/bilateral_mapping_receipt.json','evaluation/gripper_semantics_audit.json',
        'evaluation/gripper_source_mapping.csv',
        'source/gripper_state_mapping.py','source/make_windows_handoff.py']:
        new=('evidence/bridge01/'+Path(p).name if p.startswith(('evaluation/','source/')) and p!='source/make_windows_handoff.py'
             else p)
        file(B1/p,new)
    file(B1/'runs/restore_v3/restore_identity.json','evidence/parent/bridge01_restore_identity.json')
    file(B1/'runs/restore_v3/isolation_result.json','evidence/parent/bridge01_restore_isolation.json')
    file(B1/'evaluation/native_admission.json','evidence/parent/bridge01_native_admission.json')
    # Native loader resources: only the matching frozen package and exact URDF/SRDF.
    for p in (B1/'runtime/worktree').rglob('*'):
        if p.is_file() and not p.is_symlink() and p.name!='experiment_storage.json':
            file(p,str(p.relative_to(B1)))
    runtime=root/'runtime/worktree/.runtime'
    (runtime/'mujoco-3.2.3').symlink_to((B1/'runtime/worktree/.runtime/mujoco-3.2.3').resolve(strict=True),target_is_directory=True)
    s=json.loads((B1/'runtime/worktree/.runtime/experiment_storage.json').read_bytes())
    s['backends']['ssd'].update(experiment_root=str(dest),archive_root=str(dest/'archive_placeholder'),
        ros_log_root=str(dest/'ros'),maintenance_root=str(dest/'runs'))
    write(runtime/'experiment_storage.json',s)
    write(root/'audit/locked_inputs.json',ledger)
    s=json.loads((root/'evidence/parent/settled_snapshot.json').read_bytes())
    r=json.loads((root/'evidence/parent/bridge01_restore_identity.json').read_bytes())
    a=json.loads((root/'evidence/parent/bridge01_native_admission.json').read_bytes())
    q={k:v['qpos'] for k,v in r['robot_joints'].items()}
    assert iso_status(root) and s['passed'] and r['exact_full_vector_after_forward']
    assert r['model_sha256']==s['model_sha256']==ledger['models/frozen_scene/model.xml']['sha256']
    assert a['named_joint_positions_unchanged']==q
    assert all(q[k]==s['qpos'][v['qpos_address']] for k,v in r['robot_joints'].items())
    for kind in ('original','observed'):
        write(root/f'configs/probe_{kind}_state.json',dict(
            operation=f'probe_{kind}_state',state_kind='measured_bilateral_joint_state',
            model_hash=r['model_sha256'],scene_hash=r['scene_sha256'],source_run_id=s['source_run_id'],
            source_step=s['source_step'],simulation_time=s['source_simulated_seconds'],
            units=dict(prismatic='m',revolute='rad'),joint_positions=q))
    write(root/'configs/runtime_budget.json',dict(cpu_affinity=[0,1],timeout_s=120,
        permitted_operations=['probe_original_state','probe_observed_state','check_observed_state'],
        new_mujoco_steps=0, actuator_target_writes=0, ctrl_writes=0, hardware_connections=0))


def iso_status(root):
    a=json.loads((root/'evidence/parent/bridge01_restore_isolation.json').read_bytes())
    return a['passed'] and a['sandbox']['private_namespace_verified'] and not a['boundary_attempts']


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--stage',type=Path,required=True);p.add_argument('--dest',type=Path,required=True)
    a=p.parse_args();copy(a.stage.resolve(),a.dest)
