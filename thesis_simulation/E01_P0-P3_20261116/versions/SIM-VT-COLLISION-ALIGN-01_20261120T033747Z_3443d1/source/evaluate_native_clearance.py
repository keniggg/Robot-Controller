"""Evaluate the single archived native result against pre-frozen triangle FK bounds."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import struct

def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
    return h.hexdigest()

def read(p):
    return json.loads(p.read_bytes())

def write(p,r):
    with p.open('x',encoding='utf-8') as f:
        f.write(json.dumps(r,indent=2,ensure_ascii=False,allow_nan=False)+'\n')

def b64(v):
    return struct.pack('<d',float(v))

def yes(v):
    assert v in (True,False,'true','false'),v
    return v is True or v=='true'

def allowed(mat):
    assert not mat['default_names'] and not mat['default_values']
    return {(a,b) for a,row in zip(mat['names'],mat['entries']) for b,v in zip(mat['names'],row) if yes(v)}

def main(root,output):
    paths=dict(native='runs/native_fcl/native_result.json',native_probe='runs/native_probe/native_result.json',
        receipt='runs/native_fcl/native_receipt.json',iso='runs/native_fcl/isolation_result.json',
        token='configs/one_shot_static_fcl_contract.json',lock='runs/native_fcl/fcl_single_use.lock',
        fk='fk/fk_mesh_crosscheck.json',scene='configs/observed_scene.json',srdf='evidence/source_excerpt/native_srdf__alicia_d_descriptions.srdf')
    s={k:root/v for k,v in paths.items()}
    evidence={k:dict(path=paths[k],sha256=sha(v)) for k,v in s.items()}
    r=read(s['native']); probe=read(s['native_probe']); receipt=read(s['receipt'])
    iso=read(s['iso']); token=read(s['token']); fk=read(s['fk']); scene=read(s['scene'])
    assert iso['passed'] and iso['sandbox']['private_namespace_verified'] and iso['seccomp']['installed']
    assert not iso['seccomp']['network_syscalls_permitted'] and not (iso['source_changed'] or iso['import_violations'] or iso['boundary_attempts'])
    assert r['used_contract_sha256']==s['lock'].read_text().strip()==evidence['token']['sha256']
    assert receipt['native_sha256']==evidence['native']['sha256'] and receipt['sources']['contract']['sha256']==evidence['token']['sha256']
    assert token['fk_receipt_sha256']==evidence['fk']['sha256'] and token['scene_sha256']==evidence['scene']['sha256']
    assert token['srdf_sha256']==evidence['srdf']['sha256']
    assert int(r['fcl_invocation_count'])==1 and yes(r['actual_fcl_executed']) and yes(r['collision_result_available'])
    assert int(probe['fcl_invocation_count'])==0 and not yes(probe['actual_fcl_executed'])
    assert r['moveit_version']=='1.1.16' and r['fcl_version_at_compile']=='0.6.1'
    assert r['wrist_collision_representation']=='measured_camera_triangle_mesh'
    for key in ('link_world_transforms','collision_bodies','joint_readback','mechanical_position_bounds'):
        assert r[key]==probe[key],key
    assert len(r['joint_readback'])==8 and all(b64(v)==b64(token['joint_positions'][k]) for k,v in r['joint_readback'].items())
    objects={o['id']:o for o in scene['objects']}
    assert r['world_objects'] and len(r['world_objects'])==3
    for x in r['world_objects']:
        obj=objects[x['id']]
        assert x['type']==obj['type'] and [float(k) for k in x['size']]==obj['size']
        assert [float(k) for k in x['transform']]==obj['transform']
    a=allowed(r['collision_acm_before']); b=allowed(r['collision_acm_after'])
    extra=b-a
    assert len(a)==58 and not (a-b) and extra=={('observed_support','base_link'),('base_link','observed_support')}
    assert all(float(z['padding_m'])==0. and float(z['scale'])==1. for z in r['collision_padding_scale'].values())
    assert not yes(r['world_world_queried']) and not yes(r['cross_engine_pass_authority'])
    for k in ('original_command_path_invoked','planned','motion_authority','hardware_connected'):
        assert not yes(r[k]),k
    for k in ('integrations','actuator_target_writes','ctrl_writes'):
        assert int(r[k])==0,k
    measurements=[]
    for group,key,bound in [('robot_world','distance_robot_world','robot_world_global_m'),
                             ('robot_self','distance_robot_self','self_global_m')]:
        item=r[key]
        err=float(fk['signed_envelope'][bound])
        value=float(item['distance_m']) if yes(item['available']) else None
        above=math.isfinite(value) and value>err if value is not None else False
        quantities=dict(scope=group, best_native_distance_m=value,triangle_fk_envelope_m=err,
            point_pair=[item.get('first'),item.get('second')],separated_from_envelope=above,
            minimum_after_triangle_fk_bound_m=None if value is None else value-err)
        measurements.append(quantities)
    collided=yes(r['numerical_collision'])
    status='BLOCKED' if collided else 'AMBIGUOUS' if yes(r['contact_cap_reached']) or not all(x['separated_from_envelope'] for x in measurements) else 'SAME_STATE_NATIVE_FCL_PASS'
    if not collided: assert int(r['contact_count'])==0 and not r['colliding_pairs']
    output.mkdir(parents=True,exist_ok=True)
    write(output/'native_static_fcl_verdict.json',dict(status=status,representation='measured_camera_triangle_mesh',
        source_run_id=r['source_run_id'],step=int(r['source_step']),sim_time_s=float(r['simulation_time']),
        exact_observed_state=True,source_target_world_center_m=[objects['diagnostic_target']['transform'][k] for k in (3,7,11)],
        collision_query_count=1,telemetry_distance_only_queries=2, collision=collided,
        contact_count=int(r['contact_count']),contact_cap_reached=yes(r['contact_cap_reached']),collision_pairs=r['colliding_pairs'] or [],
        default_padding_m=0,default_scale=1,baseline_srdf_allowed_undirected_count=29,
        extra_acm_pair=['base_link','observed_support'],distance=measurements,
        world_world_queried=False,mujoco_hull_fcl_diagnostic='NOT_RUN',cross_engine_equivalence='NOT_CLAIMED',
        valid_scope='single state and research MoveIt authored triangle representation; result is outside measured triangle FK uncertainty',
        unresolved='different hull/triangle model form and independent solver behaviour; no uncertainty certification for another state or engine',
        planning_authority=False,motion_authority=False,evidence=evidence))
    with (output/'native_fcl_clearance.csv').open('x',encoding='utf-8',newline='') as f:
        w=csv.writer(f); w.writerow(['scope','native_clearance_m','triangle_fk_envelope_m','pair_first','pair_second','strictly_beyond_envelope'])
        for x in measurements:w.writerow([x['scope'],x['best_native_distance_m'],x['triangle_fk_envelope_m'],*x['point_pair'],x['separated_from_envelope']])


if __name__=='__main__':
    a=argparse.ArgumentParser(description=__doc__);a.add_argument('--root',type=Path,required=True);a.add_argument('--output',type=Path,required=True)
    args=a.parse_args();main(args.root,args.output)
