"""Freeze the per-checkpoint native executable and immutable source references."""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import subprocess

ORIG=Path('/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/SIM-VT-COLLISION-ALIGN-01_20261120T033747Z_3443d1')


def sha(path):
    with path.open('rb') as f:
        h=hashlib.sha256()
        for c in iter(lambda:f.read(1024*1024),b''):h.update(c)
        return h.hexdigest()


def write(p,a):
    with p.open('x',encoding='utf-8') as f:
        f.write(json.dumps(a,ensure_ascii=False,indent=2)+'\n')


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--stage',type=Path,required=True)
    ap.add_argument('--version',type=Path,required=True)
    args=ap.parse_args()
    stage=args.stage.resolve()
    version=args.version
    assert version.name.startswith('SIM-VT-CONTROL-HANDOFF-01_') and version.is_absolute()
    build=ORIG/'source/build_native_collision_align.py'
    parent_receipt=json.loads((ORIG/'source/native_collision_align_build_receipt.json').read_bytes())
    spec=importlib.util.spec_from_file_location('frozen_build_receipt', str(build))
    m=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    compilation=m.describe(stage/'runtime/bin/native_control_handoff',
            stage/'source/native_control_handoff.cpp',stage/'source/native_control_handoff_build_command.json',0)
    assert compilation['critical_dependencies']==parent_receipt['critical_dependencies']
    compilation['parent_native_receipt_sha256']=sha(ORIG/'source/native_collision_align_build_receipt.json')
    compilation['scope']='original ABI; single-use fixed-reference-hold continuation static triangle checks'
    new='source/native_control_handoff_build_receipt.json'
    write(stage/new,compilation)
    tracked={
          'native_binary':'runtime/bin/native_control_handoff','urdf':'models/research/observed_state_measured_camera_collision.urdf',
          'srdf':'models/research/alicia_original.srdf','compiled_geometry_receipt':'evidence/compiled_collision_receipt.json',
          'fk_baseline_receipt':'evidence/align_fk_baseline.json','settled_snapshot':'evidence/settled_snapshot.json',
          'build_receipt':new}
    mesh=stage/'models/frozen_scene/assets'
    # Historical contract is a provenance-only list of measured assets. No
    # inherited signing time, approval, or old token bytes enter this profile.
    expected={p.name:sha(p) for p in mesh.glob('*.STL') if p.name!='Grasp_base_original.STL'}
    need=('Grasp_base.STL','Grasp_base_measured_camera.STL','base_link.STL',*(f'Link{i}.STL' for i in range(1,9)))
    assert set(need)<=set(expected)
    all_hashes={name:expected[name] for name in need}
    freeze=dict(kind='control_handoff_static_fcl_profile',
          model_sha256='f2dc05fafac156151564496982ebadad54f828720a2fc76e673458cd1a8fae57',
          source_run_id='SIM-VT-SETTLE-03_20261119T161332Z_970a5b_physical',source_step=128,
          allowed_pair=['base_link','observed_support'],max_queries=3,
          allowed_checkpoints=['start','mid_if_reaches_500_steps','end_if_new_state'],
          per_query_wall_s=10.0,motion_authority=False,mesh_dir=str(version/'models/frozen_scene/assets'),
          mesh_sha256=all_hashes,
          native_clearance_scope='discrete original native triangle FCL at each observed state; no continuous/cross-engine claim')
    freeze.update({k:{'path':str(version/p),'sha256':sha(stage/p)} for k,p in tracked.items()})
    write(stage/'configs/fcl_handoff.json',freeze)

if __name__=='__main__':main()
