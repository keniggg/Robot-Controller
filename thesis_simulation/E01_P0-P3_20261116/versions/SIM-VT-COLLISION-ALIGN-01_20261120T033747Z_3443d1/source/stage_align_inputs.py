"""Copy only hash-verified parents into the independent collision research version."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil

VERSIONS=Path('/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions')
B2=VERSIONS/'SIM-VT-STATE-BRIDGE-02_20261120T021941Z_afe7f6'
B1=VERSIONS/'SIM-VT-STATE-BRIDGE-01_20261120T015318Z_72ccf9'
FIX=VERSIONS/'SIM-VT-FIXTURE-02_20261119T095348Z_f41a80'


def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
    return h.hexdigest()


def dump(p,v):
    with p.open('x',encoding='utf-8') as f:
        f.write(json.dumps(v,ensure_ascii=False,indent=2,allow_nan=False)+'\n')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--stage',type=Path,required=True)
    p.add_argument('--dest',type=Path,required=True)
    a=p.parse_args(); root=a.stage.resolve(); dest=a.dest
    assert dest.parent==VERSIONS and dest.name.startswith('SIM-VT-COLLISION-ALIGN-01_')
    index={}
    for base in (B2,B1,FIX):
        for line in (base/'SHA256SUMS').read_text().splitlines():
            h,k=line.split(maxsplit=1); index[base/k]=h
    ledger={}
    def own(path,out):
        h=index[path]
        assert sha(path)==h,str(path)
        p=root/out
        p.parent.mkdir(parents=True,exist_ok=True)
        with p.open('xb') as dest_f,path.open('rb') as src_f:shutil.copyfileobj(src_f,dest_f)
        assert sha(p)==h
        ledger[str(out)]=dict(path=str(path),sha256=h)
    paths=['source/make_windows_handoff.py','source/read_mujoco_kinematics.py',
           'models/research/observed_state_only.urdf','evidence/mapping_inputs/native_model.urdf',
           'evidence/source_excerpt/native_srdf__alicia_d_descriptions.srdf',
           'evidence/source_excerpt/native_provenance__provenance.json',
           'evidence/source_excerpt/original_native__moveit_native_core.cpp',
           'evidence/mapping_inputs/frozen_native_core.cpp',
           'evidence/parent/settled_snapshot.json','evidence/parent/post_settle_revalidation.json',
           'evidence/parent/bridge01_restore_identity.json','evidence/parent/fixed_fixture_contract.json',
           'evidence/parent/fixture_scene.json',
           'evidence/geometry_source/measured_camera.py','evidence/geometry_source/measured_camera_audit.json',
           'configs/observed_scene.json']
    paths.extend(str(x.relative_to(B2)) for x in (B2/'models/frozen_scene').rglob('*') if x.is_file())
    paths.extend(str(x.relative_to(B2)) for x in (B2/'runtime/worktree').rglob('*')
                 if x.is_file() and not x.is_symlink() and x.name!='experiment_storage.json')
    for rel in paths:
        own(B2/rel,rel)
    for rel in ['audit/observed_model_identity.json','audit/observed_state_only.diff','audit/current_fixture_candidate.json',
                'evaluation/fk_geometry_crosscheck.json','evaluation/fk_mesh_crosscheck.csv','evaluation/acceptance.json',
                'configs/probe_observed_state.json']:
        own(B2/rel,'evidence/bridge02/'+Path(rel).name)
    own(FIX/'source/native_build/results.json','evidence/parent/fixture_native_build.json')
    w=root/'runtime/worktree/.runtime'
    (w/'mujoco-3.2.3').symlink_to((B2/'runtime/worktree/.runtime/mujoco-3.2.3').resolve(strict=True),target_is_directory=True)
    s=json.loads((B2/'runtime/worktree/.runtime/experiment_storage.json').read_bytes())
    s['backends']['ssd'].update(experiment_root=str(dest),archive_root=str(dest/'archive_placeholder'),
        ros_log_root=str(dest/'ros'),maintenance_root=str(dest/'runs'))
    dump(w/'experiment_storage.json',s)
    dump(root/'audit/locked_inputs.json',ledger)
    q=json.loads((root/'evidence/bridge02/probe_observed_state.json').read_bytes())
    state=json.loads((root/'evidence/parent/settled_snapshot.json').read_bytes())
    n=json.loads((root/'evidence/parent/bridge01_restore_identity.json').read_bytes())
    assert q['joint_positions']=={k:state['qpos'][v['qpos_address']] for k,v in n['robot_joints'].items()}
    assert state['source_step']==q['source_step']==128 and q['simulation_time']==state['source_simulated_seconds']
    q['scene_hash']=ledger['configs/observed_scene.json']['sha256']
    dump(root/'configs/probe_observed_state.json',q)
    dump(root/'configs/budget.json',dict(cpu_affinity=[0,1],wall_timeout_s=100,collision_queries_max=1,
        state_step=128,physics_steps=0,ctrl_writes=0,actuator_targets=0))
    s=dict(q)
    s.update(operation='check_observed_state',objects=json.loads((root/'configs/observed_scene.json').read_bytes())['objects'])
    dump(root/'configs/check_candidate.json',s)


if __name__=='__main__':main()
