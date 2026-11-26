"""Independent offline provenance check for one sealed real FCL response."""
import argparse
import hashlib
import json
import struct
from pathlib import Path


def bits(n): return struct.pack('<d',float(n))
def read(root, rel): return json.loads((root/rel).read_bytes())


def sha(path):
    with path.open('rb') as f:
        h=hashlib.sha256()
        for c in iter(lambda:f.read(1024*1024),b''):
            h.update(c)
        return h.hexdigest()


def expand_acm(x):
    assert x['default_names']==x['default_values']==''
    names=x['names']
    assert len(names)==len(set(names))==len(x['entries'])
    assert all(len(y)==len(names) for y in x['entries'])
    return {(p,q) for i,p in enumerate(names) for j,q in enumerate(names) if x['entries'][i][j]=='true'}


def audit(root):
    paths=('runs/native_probe/native_result.json','runs/native_fcl/native_result.json',
           'configs/one_shot_static_fcl_contract.json','configs/check_candidate.json',
           'configs/observed_scene.json','runs/native_fcl/isolation_result.json',
           'evidence/parent/bridge01_restore_identity.json','fk/fk_mesh_crosscheck.json',
           'runs/native_fcl/fcl_single_use.lock')
    pre,r,token,req,scene,iso,sealed,fk=(read(root,p) for p in paths[:-1])
    assert int(pre['fcl_invocation_count'])==0 and not (pre['actual_fcl_executed']=='true')
    assert int(r['fcl_invocation_count'])==1 and r['actual_fcl_executed']=='true' and r['world_world_queried']=='false'
    assert r['operation']=='check_observed_state' and r['moveit_version']=='1.1.16'
    assert r['fcl_version_at_compile']=='0.6.1' and r['wrist_collision_representation']=='measured_camera_triangle_mesh'
    assert r['exact_native_state']=='true' and r['left_then_right_satisfies_bounds']=='true'
    assert pre['joint_readback']==r['joint_readback'] and pre['collision_bodies']==r['collision_bodies']
    assert pre['link_world_transforms']==r['link_world_transforms']
    assert r['wrist_collision_representation']==pre['wrist_collision_representation']
    assert r['source_run_id']==sealed['source_run_id'] and int(r['source_step'])==sealed['source_step']==128
    assert bits(r['simulation_time'])==bits(sealed['simulation_time_s'])
    assert set(r['joint_readback'])==set(req['joint_positions'])==set(sealed['robot_joints'])==set(token['joint_positions'])
    for k,v in r['joint_readback'].items():
        assert bits(v)==bits(req['joint_positions'][k])==bits(sealed['robot_joints'][k]['qpos'])==bits(token['joint_positions'][k])
    assert req['objects']==token['world_objects']==scene['objects']
    for observed, expected in zip(r['world_objects'],req['objects']):
        assert observed['id']==expected['id'] and observed['type']==expected['type']
        for k in ('size','transform'):
            assert [bits(v) for v in observed[k]]==[bits(v) for v in expected[k]]
    assert sha(root/paths[2])==r['used_contract_sha256']==(root/paths[-1]).read_text().strip()
    assert token['request_sha256']==sha(root/paths[3]) and token['scene_sha256']==sha(root/paths[4])
    assert token['fk_receipt_sha256']==sha(root/paths[7])
    assert iso['passed'] and iso['sandbox']['private_namespace_verified'] and iso['seccomp']['installed']
    assert not (iso['source_changed'] or iso['import_violations'] or iso['boundary_attempts'])
    a,b=(expand_acm(r[k]) for k in ('collision_acm_before','collision_acm_after'))
    assert b-a=={('base_link','observed_support'),('observed_support','base_link')} and not (a-b)
    assert len(a)==58 and len(b)==60
    assert all(d['padding_m']=='0' and d['scale']=='1' for d in r['collision_padding_scale'].values())
    assert all(r[k]=='0' for k in ('integrations','actuator_target_writes','ctrl_writes'))
    assert all(r[k]=='false' for k in ('motion_authority','planned','hardware_connected','original_command_path_invoked'))
    assert r['contact_count']=='0' and r['colliding_pairs']=='' and r['contact_cap_reached']=='false'
    bounds={}
    for group,name in (('robot_world','distance_robot_world'),('self','distance_robot_self')):
        x=r[name]; t=float(x['distance_m'])
        assert x['available']==x['positive_clearance']=='true' and x['native_collision_flag']=='false'
        e=fk['signed_envelope'][group+'_global_m'];assert t>e
        bounds[group]=dict(pair=[x['first'],x['second']],reported_clearance_m=t,
            fk_triangle_bound_m=e,clearance_minus_bound_m=t-e)
    return dict(status='PASS',native_scope='native triangle mesh, same physical state',fcl_invocations=1,
        native_collision_count=0,native_contacts=0,world_world_queried=False,
        temporary_fixture_contract='used once; hash matches atomic marker',symmetric_allowed_pair_counts=[len(a)//2,len(b)//2],
        added_allowed_pairs=[['base_link','observed_support']],exact_loaded_collision_geometry_equal_probe_to_query=True,
        exact_states_equal_prequery_captured_query_token_and_source=True,
        separate_native_clearance_checks=bounds,motion_authority=False,
        inputs=[dict(path=p,sha256=sha(root/p)) for p in paths])


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    a=p.parse_args()
    print(json.dumps(audit(a.root),ensure_ascii=False,indent=2,allow_nan=False))
