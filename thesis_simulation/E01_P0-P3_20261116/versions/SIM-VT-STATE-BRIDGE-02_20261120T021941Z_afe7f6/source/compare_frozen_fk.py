"""Compare native RobotState transforms and live collision meshes to frozen MuJoCo."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import struct
from xml.etree import ElementTree as ET

import numpy as np

ORIGINAL_URDF_SHA='7812d6b69e854ed9f37b4e3cbd813ecd53dab3504065b2d04d287abc6fd852e0'
SOURCE_NAMES=('base_link',)+tuple('Link%d' % n for n in range(1,9))+('Grasp_base',)
WRIST_BYTES_ORIGINAL='ac32d9d5aada7ef2d49a76fefa06fc0c5262567488192020260bbce6475cff48'
WRIST_BYTES_MEASURED='07e4d4e1438f859511e38f6978e03347dda50ef204312dd1e5cfb4220f8036e7'


def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as stream:
        for x in iter(lambda: stream.read(1024*1024),b''):
            h.update(x)
    return h.hexdigest()


def ref(p, root):
    try: name = str(p.relative_to(root))
    except ValueError: name = str(p)
    return dict(path=name, sha256=sha(p),bytes=p.stat().st_size)


def need(c, message):
    if not c:
        raise ValueError(message)


def data(p):
    return json.loads(p.read_bytes())


def vals(s):
    return [float(x) for x in s.split()]


def affine(xyz, rot):
    t=np.eye(4)
    t[:3,:3]=rot
    t[:3,3]=xyz
    return t


def rot(axis, t):
    n=np.asarray(axis,dtype=float)
    n/=np.linalg.norm(n)
    x,y,z=n
    cross=np.array(((0.,-z,y),(z,0.,-x),(-y,x,0.)))
    return np.eye(3)*math.cos(t)+np.outer(n,n)*(1.-math.cos(t))+cross*math.sin(t)


def delta(a,b):
    da=b[:3,3]-a[:3,3]
    r=a[:3,:3].T@b[:3,:3]
    skew=np.array((r[2,1]-r[1,2],r[0,2]-r[2,0],r[1,0]-r[0,1]))*0.5
    return dict(translation_vector_m=da.tolist(),translation_norm_m=float(np.linalg.norm(da)),
                rotation_rad=abs(math.atan2(np.linalg.norm(skew),(np.trace(r)-1.)*.5)),
                matrix_max_abs_diff=float(np.max(np.abs(a-b))))


def t(value):
    return np.asarray(value,dtype=float).reshape((4,4))


def analytical_urdf_fk(urdf, expected_q):
    parents={j.find('child').get('link'):j for j in urdf.findall('joint')}
    child_t={'base_link':np.eye(4)}
    def comp(child):
        if child in child_t:return child_t[child]
        j=parents[child]
        o=j.find('origin')
        x,y,z=vals(o.get('rpy'))
        xyz=vals(o.get('xyz'))
        transfer=affine(xyz,rot((0,0,1),z)@rot((0,1,0),y)@rot((1,0,0),x))
        if j.get('type') != 'fixed':
            axis=np.asarray(vals(j.find('axis').get('xyz')),dtype=float)
            a=expected_q[j.get('name')]
            if j.get('type')=='prismatic':
                state=affine(a*axis,np.eye(3))
            else:
                need(j.get('type')=='revolute','UNKNOWN_SOURCE_JOINT_TYPE')
                state=affine((0,0,0),rot(axis,a))
            transfer=transfer@state
        child_t[child]=comp(j.find('parent').get('link'))@transfer
        return child_t[child]
    for child in parents:comp(child)
    return child_t


def stl(path):
    raw=path.read_bytes()
    n,=struct.unpack_from('<I',raw,80)
    need(len(raw)==84+50*n,'INVALID_BINARY_STL:'+str(path))
    dtype=np.dtype([('normal','<f4',(3,)),('xyz','<f4',(3,3)),('attribute','<u2')])
    f=np.frombuffer(raw,dtype=dtype,count=n,offset=84)
    v=f['xyz'].astype(float)
    need(np.isfinite(v).all(),'NONFINITE_BINARY_MESH')
    return raw,v


def bound(v):
    a=v.reshape(-1,3)
    return dict(min_m=a.min(axis=0).tolist(),max_m=a.max(axis=0).tolist())


def canonical_faces(v):
    # Compare triangle coordinates regardless of vertex/face order, with
    # ±0 normalized numerically. No rounding or geometric tolerance.
    n = np.asarray(v,dtype=np.float64).copy().reshape(-1,3,3)
    n[n==0.0] = 0.0
    geom = np.lexsort((n[:,:,2],n[:,:,1],n[:,:,0]),axis=1)
    full = n[np.arange(n.shape[0])[:,None],geom].reshape(-1,9)
    return np.ascontiguousarray(full[np.lexsort(tuple(full[:,j] for j in range(8,-1,-1)))])


def input_mimic_only(u, v):
    original=ET.parse(u).getroot()
    changed=ET.parse(v).getroot()
    left=original.find("joint[@name='left_finger']")
    mp=left.find('mimic')
    need(mp is not None and mp.get('joint')=='right_finger'
         and float(mp.get('multiplier','1'))==-1 and float(mp.get('offset','0'))==0,'UNBOUND_MIMIC')
    mim=dict(mp.attrib)
    left.remove(mp)
    def structural(elem):
        return (elem.tag, tuple(sorted(elem.attrib.items())), (elem.text or '').strip(),
                tuple(structural(x) for x in elem))
    need(structural(original)==structural(changed),'URDF_CHANGES_BEYOND_EXACT_LEFT_MIMIC')
    return changed,mim


def write(p,v):
    with p.open('x',encoding='utf-8') as f:
        f.write(json.dumps(v,ensure_ascii=False,indent=2,allow_nan=False)+'\n')


def compare(a):
    need(sha(a.original_urdf)==ORIGINAL_URDF_SHA,'ORIGINAL_URDF_SHA_MISMATCH')
    u,mimic=input_mimic_only(a.original_urdf,a.observed_urdf)
    m=data(a.mujoco); n=data(a.native)
    need(m['status']=='SEALED_MUJOCO_KINEMATICS_PASS' and m['exact_qpos_preserved']
         and m['fresh_ctrl_unchanged'] and m['physics_steps']==m['data_ctrl_writes']==0,
         'BAD_MUJOCO_KINEMATICS')
    q={k:j['qpos'] for k,j in m['joints'].items()}
    need(n['operation']=='probe_observed_state' and n['model_left_is_mimic'] in (False,'false')
         and n['exact_native_state'] in (True,'true') and n['actual_fcl_executed'] in (False,'false')
         and n['source_run_id']==m['source_run_id'] and int(n['source_step'])==m['source_step']
         and float(n['simulation_time'])==m['simulation_time']
         and {k:float(x) for k,x in n['joint_readback'].items()}==q,'NOT_EXACT_LIVE_NATIVE_STATE')
    U=analytical_urdf_fk(u,q)
    need(set(n['collision_bodies'])==set(m['robot_collision'])==set(SOURCE_NAMES),'UNEXPECTED_ROBOT_GEOMETRY_SET')
    detail={}; fk_rows=[]
    for link in SOURCE_NAMES:
        mcol=m['robot_collision'][link]; pieces=n['collision_bodies'][link]
        need(len(pieces)==1 and mcol['active_collision'],'UNEXPECTED_SHAPE_COUNT:'+link)
        ncol=pieces[0]
        definition=u.find("link[@name='%s']/collision/geometry/mesh"%link)
        need(ncol['shape_type']=='MESH' and ncol['mesh_resource']==definition.get('filename'),'NATIVE_MESH_UNBOUND:'+link)
        mp=a.asset_dir/Path(mcol['raw_mesh']['path']).name
        npth=a.asset_dir/ncol['mesh_resource'].split('/')[-1]
        need(sha(mp)==mcol['raw_mesh']['sha256'],'MJ_COLLISION_MESH_HASH_MISMATCH:'+link)
        scale_u=vals(definition.get('scale','1 1 1'))
        scale_m=mcol['scale']
        mraw,mv=stl(mp); nraw,nv=stl(npth)
        ne=np.asarray(ncol['vertices_local_xyz'],dtype=float).reshape((-1,3))
        nn=np.asarray(ncol['triangle_indices'],dtype=int).reshape((-1,3))
        need(len(ne)==int(ncol['vertex_count']) and len(nn)==int(ncol['triangle_count'])
             and nn.min()>=0 and nn.max()<len(ne),'NATIVE_MESH_ARRAY_INVALID:'+link)
        actual=canonical_faces(ne[nn])
        encoded=canonical_faces(nv*np.asarray(scale_u))
        geometry_exact=(actual.shape==encoded.shape and np.array_equal(actual,encoded))
        mpose=t(m['link_world_transforms'][link]); npose=t(n['link_world_transforms'][link])
        mw=t(mcol['raw_mesh_world_transform']); nw=t(ncol['collision_world_transform'])
        diff_link=delta(mpose,npose); diff_mesh=delta(mw,nw)
        m_meters=mv.reshape(-1,3)*np.asarray(scale_m)
        n_meters=nv.reshape(-1,3)*np.asarray(scale_u)
        mp_world=m_meters@mw[:3,:3].T+mw[:3,3]
        np_world=n_meters@nw[:3,:3].T+nw[:3,3]
        sources_equal=(sha(mp)==sha(npth))
        max_world_diff=float(np.linalg.norm(mp_world-np_world,axis=1).max()) if sources_equal and scale_u==scale_m else None
        z=dict(mujoco_mesh=ref(mp,a.root),moveit_mesh=ref(npth,a.root),
               exact_same_mesh_source=sources_equal,
               native_instantiated_mesh_exact_triangles_as_source=bool(geometry_exact),
               scale_mujoco=scale_m,scale_native=scale_u,
               mujoco_triangles=len(mv),native_instantiated_triangles=len(nn),native_source_triangles=len(nv),
               mj_geom_id=mcol['geom_id'],mj_geom_owner=mcol['geom_index_owner'],
               mj_contype=mcol['contype'],mj_conaffinity=mcol['conaffinity'],
               mujoco_local_mesh_bounds=bound(m_meters),native_source_local_mesh_bounds=bound(n_meters),
               mujoco_world_mesh_bounds=bound(mp_world),native_source_world_mesh_bounds=bound(np_world),
               max_matching_source_vertex_world_displacement_m=max_world_diff,
               link_fk_difference=diff_link,raw_mesh_fk_difference=diff_mesh,
               native_vs_analytical_URDF_fk_difference=delta(U[link],npose),
               mujoco_decentered_mesh_vs_own_body=delta(mpose,mw))
        if link=='Grasp_base':
            need(sha(mp)==WRIST_BYTES_MEASURED and sha(npth)==WRIST_BYTES_ORIGINAL,'WRIST_SOURCE_IDENTITY_CHANGED')
            xyz_diff=np.linalg.norm(mv-nv,axis=2)
            z['triangles_with_changed_local_vertex_coordinates']=int(np.sum(np.any(xyz_diff>0.,axis=1)))
            z['max_same_record_local_vertex_displacement_m']=float(xyz_diff.max())
            z['local_axis_minimum_differences_m']=(m_meters.min(0)-n_meters.min(0)).tolist()
            r0=np.frombuffer(mraw,dtype=np.uint8,offset=84).reshape(-1,50)
            r1=np.frombuffer(nraw,dtype=np.uint8,offset=84).reshape(-1,50)
            z['binary_records_changed']=int(np.sum(np.any(r0!=r1,axis=1)))
        detail[link]=z
        fk_rows.append(dict(link=link,mj_geom_id=mcol['geom_id'],same_mesh_bytes=sources_equal,
            native_triangles_match_source=geometry_exact,mujoco_scale=" ".join(map(str,scale_m)),
            native_scale=" ".join(map(str,scale_u)),link_origin_delta_um=diff_link['translation_norm_m']*1e6,
            link_rotation_delta_urad=diff_link['rotation_rad']*1e6,
            raw_mesh_origin_delta_um=diff_mesh['translation_norm_m']*1e6,
            raw_mesh_rotation_delta_urad=diff_mesh['rotation_rad']*1e6,
            max_corresponding_mesh_vertex_world_delta_um=None if max_world_diff is None else max_world_diff*1e6,
            native_vs_analytical_urdf_translation_um=z['native_vs_analytical_URDF_fk_difference']['translation_norm_m']*1e6,
            native_vs_analytical_urdf_rotation_urad=z['native_vs_analytical_URDF_fk_difference']['rotation_rad']*1e6))
    wrist=detail['Grasp_base']
    need(not wrist['exact_same_mesh_source'] and wrist['triangles_with_changed_local_vertex_coordinates']>0,
         'WRIST_BLOCKER_NOT_OBSERVED')
    inputs=[a.mujoco,a.native,a.original_urdf,a.observed_urdf]
    additional_evidence={}
    if a.measured_camera:
        e=data(a.measured_camera);inputs.append(a.measured_camera)
        need(e['derived_asset']['sha256']==WRIST_BYTES_MEASURED
             and e['original_asset']['sha256']==WRIST_BYTES_ORIGINAL
             and e['camera_triangles_moved']==wrist['triangles_with_changed_local_vertex_coordinates'],
             'Wrist mesh derivation and recomputed differences mismatch')
        additional_evidence=dict(camera_triangles_moved=e['camera_triangles_moved'],
                                  forward_angle_change_deg=e['forward_angle_change_deg'],
                                  mount_source=e['mounting_source'],limitations=e['limitations'])
    write(a.output/'fk_geometry_crosscheck.json',dict(
        status='BLOCKED',stop_code='FROZEN_WRIST_COLLISION_GEOMETRY_MISMATCH',
        original_urdf_mimic_removed_only=True,removed_mimic=mimic,
        source_run_id=m['source_run_id'],source_step=m['source_step'],simulation_time=m['simulation_time'],
        original_mechanical_qpos_preserved=True,materialized_exact_native_RobotState=True,
        zero_step_fk_from_mujoco=True,collision_check_executed=False,nonzero_motion_authority=False,
        no_equivalence_threshold_used=True,
        note='Link frame deltas are reported, not accepted via a hidden tolerance. Unmodified URDF preserves its own CAD but does not preserve the measured-camera MuJoCo wrist collision surface.',
        sources=[ref(p,a.root) for p in inputs],compiled_state_readback=detail,
        wrist_camera_archive=additional_evidence))
    p=a.output/'fk_mesh_crosscheck.csv'
    with p.open('x',encoding='utf-8',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(fk_rows[0]))
        w.writeheader();w.writerows(fk_rows)


if __name__=='__main__':
    c=argparse.ArgumentParser(description=__doc__)
    c.add_argument('--root',type=Path,required=True)
    for x in ('mujoco','native','original-urdf','observed-urdf','asset-dir','output'):
        c.add_argument('--'+x,type=Path,required=True)
    c.add_argument('--measured-camera',type=Path)
    compare(c.parse_args())
