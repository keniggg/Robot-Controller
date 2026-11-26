"""Issue one native read-only query authority only after the static source gates."""
import hashlib
import json
import math
from pathlib import Path
import struct
import time
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]


def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
    return h.hexdigest()


def read(p):
    return json.loads((ROOT/p).read_bytes())


def ref(p):
    return {'path':p,'sha256':sha(ROOT/p)}


def new(p,x):
    with (ROOT/p).open('x',encoding='utf-8') as f:
        f.write(json.dumps(x,ensure_ascii=False,indent=2,allow_nan=False)+'\n')


def bits(q):
    return struct.pack('<d',float(q))


def same_q(a,b):
    return set(a)==set(b) and all(bits(a[k])==bits(b[k]) for k in a)


def pass_iso(p):
    r=read(p)
    return (r['passed'] and r['returncode']==0 and r['sandbox']['private_namespace_verified'] and r['seccomp']['installed']
            and not r['seccomp']['network_syscalls_permitted']
            and not (r['source_changed'] or r['import_violations'] or r['boundary_attempts']))


def main():
    assert ROOT.name.startswith('SIM-VT-COLLISION-ALIGN-01_') and not (ROOT/'runs/native_fcl').exists()
    model='models/frozen_scene/model.xml'
    scene='configs/observed_scene.json'
    urdf='models/research/observed_state_measured_camera_collision.urdf'
    srdf='evidence/source_excerpt/native_srdf__alicia_d_descriptions.srdf'
    binary='runtime/bin/native_collision_align'
    req='configs/check_candidate.json'
    fkp='fk/fk_mesh_crosscheck.json'
    cp='runs/compiled_mujoco/compiled_collision_receipt.json'
    np='runs/native_probe/native_result.json'
    mp='runs/mujoco_fk/mujoco_kinematics.json'
    build='source/native_collision_align_build_receipt.json'
    provenance='collision_geometry/measured_camera_source_provenance.json'
    old='evidence/parent/fixed_fixture_contract.json'
    identity='audit/research_triangle_urdf_build.json'
    for p in ('mujoco_fk','compiled_mujoco','native_probe'):
        assert pass_iso(f'runs/{p}/isolation_result.json'),p
    q=read(req); w=read(scene); fk=read(fkp); m=read(mp); n=read(np); c=read(cp); b=read(build); k=read(old)
    s=read('evidence/parent/settled_snapshot.json')
    assert q['source_step']==w['source_step']==s['source_step']==c['source_step']==128
    assert q['simulation_time']==w['simulation_time']==m['simulation_time']==c['simulation_time_s']==s['source_simulated_seconds']
    assert q['model_hash']==w['model_hash']==sha(ROOT/model)==m['model']['sha256']==c['model']['sha256']
    assert q['scene_hash']==sha(ROOT/scene)
    assert q['joint_positions']=={k:v['qpos'] for k,v in m['joints'].items()}
    assert same_q(q['joint_positions'],n['joint_readback'])
    assert n['exact_native_state']=='true' and n['left_then_right_satisfies_bounds']=='true'
    assert n['actual_fcl_executed']=='false' and n['fcl_invocation_count']=='0'
    assert n['moveit_version']=='1.1.16' and n['fcl_version_at_compile']=='0.6.1'
    assert c['status']=='COMPILED_COLLISION_GEOMETRY_PASS' and c['isolated_kernel'] and c['physics_steps']==0
    assert read(provenance)['status']=='SOURCE_GEOMETRY_IDENTITY_PASS'
    assert fk['triangle_representation_preflight']=='PASS' and fk['cross_engine_interchangeability']=='NOT_CLAIMED'
    for cc in ('robot_world_global_m','self_global_m'):
        assert math.isfinite(fk['signed_envelope'][cc]) and fk['signed_envelope'][cc]>0
    assert q['objects']==w['objects']
    roles={'diagnostic_target':'target_obb','observed_support':'fixed_base_mount_geom','carton_work_support':'carton_work_support_geom'}
    assert set(roles)=={t['id'] for t in w['objects']}
    for x in w['objects']:
        y=m['world_geoms'][roles[x['id']]]
        assert x['size']==y['size_m'] and x['transform']==y['world_transform']
        if x['id']=='diagnostic_target':
            assert x['transform'][11]==.00588577111949851
    assert m['link_world_transforms']['base_link'] == [1.,0.,0.,0.,0.,1.,0.,0.,0.,0.,1.,0.,0.,0.,0.,1.]
    assert k['allowed_pair']==['base_link','observed_support']
    assert sha(ROOT/binary)==b['binary_sha256'] and sha(ROOT/'source/native_collision_align.cpp')==b['cpp_sha256']
    assert len(b['linked_dependencies'])>=6
    for d in b['linked_dependencies']:
        assert sha(Path(d['path']))==d['sha256'],d['path']
    meshes={x.attrib['filename'].rsplit('/',1)[1] for x in ET.parse(ROOT/urdf).findall('.//mesh')}
    assert len(meshes)==11 and {'Grasp_base.STL','Grasp_base_measured_camera.STL'}<=meshes
    assets={name:sha(ROOT/'models/frozen_scene/assets'/name) for name in sorted(meshes)}
    assert assets['Grasp_base_measured_camera.STL']=='07e4d4e1438f859511e38f6978e03347dda50ef204312dd1e5cfb4220f8036e7'
    now=int(time.time())
    contract=dict(kind='same_state_static_fcl_single_use', authorized=True, operation='check_observed_state',
        issued_unix=now, expires_unix=now+600,max_queries=1,motion_authority=False,binary_sha256=sha(ROOT/binary),
        urdf_sha256=sha(ROOT/urdf),srdf_sha256=sha(ROOT/srdf),request_sha256=sha(ROOT/req),
        model_sha256=sha(ROOT/model),scene_sha256=sha(ROOT/scene),scene_path=str(ROOT/scene),
        fk_receipt_sha256=sha(ROOT/fkp),fk_receipt_path=str(ROOT/fkp),
        compiled_geometry_receipt_sha256=sha(ROOT/cp),compiled_geometry_receipt_path=str(ROOT/cp),
        allowed_pair=['base_link','observed_support'],mesh_sha256=assets,world_objects=q['objects'],
        joint_positions=q['joint_positions'],consume_marker=str(ROOT/'runs/native_fcl/fcl_single_use.lock'),
        representation='measured_camera_triangle_mesh')
    token='configs/one_shot_static_fcl_contract.json'
    evidence={f:ref(f) for f in (model,scene,srdf,req,cp,np,mp,provenance,identity,build,
        'source/native_collision_align.cpp','source/issue_static_contract.py','source/run_native_align_v2.py',
        'evidence/parent/settled_snapshot.json','evidence/parent/fixed_fixture_contract.json')}
    new(token,contract)
    new('audit/one_shot_qualification.json',dict(status='AUTHORIZED_FOR_ONE_NATIVE_TRIANGLE_STATIC_QUERY_ONLY',
        token=ref(token),qualification_evidence=evidence,dependency_closure=b['linked_dependencies'],
        historic_contract_not_used=True, candidate_world_pose_extracted_from_static_mujoco_fk=True,
        motion_authority=False, exact_alignment_scope='authored triangle correspondence, separate from MuJoCo hull',
        native_result_admission='collision remains rejection; a no-collision result only passes within triangle scope if positive applicable distances exceed pre-frozen FK bounds and native telemetry is complete'))
    print(token)


if __name__=='__main__':main()
