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

OBSERVED_URDF_SHA='a3a127d285fcc527950fd609c8eff5d605b4a470d689d81c42a150296d2941e0'
ALIGNED_URDF_SHA='9fd279d45fffdebc7314fa76a311290c0a7ffe29ff1abce3f020684389fa34ec'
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


def interval_world_transform(points, t):
    """Outward-rounded intervals for world positions using binary64 inputs."""
    lo = np.broadcast_to(t[:3,3], points.shape).copy()
    hi = lo.copy()
    for axis in range(3):
        terms = points[:,axis:axis+1]*t[:3,axis]
        lo = np.nextafter(lo+np.nextafter(terms, -np.inf), -np.inf)
        hi = np.nextafter(hi+np.nextafter(terms, np.inf), np.inf)
    return lo,hi


def distance_interval_upper(a,b):
    lower=np.nextafter(a[0]-b[1],-np.inf)
    upper=np.nextafter(a[1]-b[0],np.inf)
    maxabs=np.maximum(np.abs(lower),np.abs(upper))
    square=np.nextafter(maxabs*maxabs,np.inf)
    square_sum=np.nextafter(np.nextafter(square[:,0]+square[:,1],np.inf)+square[:,2],np.inf)
    return float(np.nextafter(np.sqrt(square_sum),np.inf).max())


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


def model_comparison(a):
    need(sha(a.baseline_urdf)==OBSERVED_URDF_SHA,'OBSERVED_SOURCE_URDF_SHA_MISMATCH')
    need(sha(a.aligned_urdf)==ALIGNED_URDF_SHA,'ALIGNED_URDF_SHA_MISMATCH')
    original=ET.parse(a.baseline_urdf).getroot()
    changed=ET.parse(a.aligned_urdf).getroot()
    link=original.find("link[@name='Grasp_base']")
    mesh=link.find("collision/geometry/mesh")
    old=mesh.get('filename')
    new=changed.find("link[@name='Grasp_base']/collision/geometry/mesh").get('filename')
    need(old.endswith('/Grasp_base.STL') and new.endswith('/Grasp_base_measured_camera.STL'),'WRIST_URI_ERROR')
    mesh.set('filename',new)
    def structural(elem):
        return (elem.tag, tuple(sorted(elem.attrib.items())), (elem.text or '').strip(),
                tuple(structural(x) for x in elem))
    need(structural(original)==structural(changed),'SOURCE_URDF_CHANGES_BEYOND_ONE_COLLISION_URI')
    return changed

def write(p,v):
    with p.open('x',encoding='utf-8') as f:
        f.write(json.dumps(v,ensure_ascii=False,indent=2,allow_nan=False)+'\n')


def compare(a):
    u=model_comparison(a)
    m=data(a.mujoco); n=data(a.native)
    need(m['status']=='SEALED_MUJOCO_KINEMATICS_PASS' and m['exact_qpos_preserved']
         and m['fresh_ctrl_unchanged'] and m['physics_steps']==m['data_ctrl_writes']==0,
         'BAD_MUJOCO_KINEMATICS')
    q={k:j['qpos'] for k,j in m['joints'].items()}
    mech_bound=n.get('left_then_right_satisfies_bounds',n.get('within_mechanical_bounds'))
    replay={k:float(x) for k,x in n['joint_readback'].items()}
    need(n['operation'] in ('probe_observed_state','probe_aligned_observed_state','probe_aligned_state')
         and n['model_left_is_mimic'] in (False,'false')
         and n['exact_native_state'] in (True,'true') and n['actual_fcl_executed'] in (False,'false')
         and mech_bound in (True,'true')
         and n['source_run_id']==m['source_run_id'] and int(n['source_step'])==m['source_step']
         and float(n['simulation_time'])==m['simulation_time'] and set(q)==set(replay)
         and all(struct.pack('<d',replay[k])==struct.pack('<d',v) for k,v in q.items()),
         'NOT_EXACT_LIVE_NATIVE_STATE')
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
        need(sources_equal and geometry_exact and scale_u==scale_m,
             'NATIVE_TRIANGLES_DIFFER_FROM_IDENTIFIED_MUJOCO_AUTHORED_SURFACE:'+link)
        if link=='Grasp_base':
            need(sha(mp)==WRIST_BYTES_MEASURED and sha(npth)==WRIST_BYTES_MEASURED,'ALIGNED_WRIST_SHA_CHANGED')
        # Every corresponding triangular point has the same barycentric
        # coefficients. The norm of its displacement is at most the largest
        # vertex displacement. Outward-rounded arithmetic accounts for the
        # finite arithmetic in this computation, not simulator solver error.
        need(scale_u==scale_m==[1.,1.,1.],'EXPECTED_EXACT_UNIT_MESH_SCALE:'+link)
        upper=distance_interval_upper(interval_world_transform(m_meters,mw),
                                      interval_world_transform(n_meters,nw))
        z['matched_triangle_surface_displacement_envelope_m']=upper
        z['paired_vertex_interval_arithmetic']='IEEE-754 each multiply/add/subtract/square/sqrt outward using nextafter'
        z['mujoco_body_world_transform']=mpose.ravel().tolist()
        z['native_link_world_transform']=npose.ravel().tolist()
        z['mujoco_authored_mesh_world_transform']=mw.ravel().tolist()
        z['native_collision_mesh_world_transform']=nw.ravel().tolist()
        z['native_collision_origin_transform']=ncol['collision_origin']
        z['mujoco_compiled_mesh_center_transform']=mcol['compiled_mesh_center_transform']
        detail[link]=z
        fk_rows.append(dict(link=link,mj_geom_id=mcol['geom_id'],same_mesh_bytes=sources_equal,
            triangle_surface_displacement_envelope_um=z['matched_triangle_surface_displacement_envelope_m']*1e6,
            native_triangles_match_source=geometry_exact,mujoco_scale=" ".join(map(str,scale_m)),
            native_scale=" ".join(map(str,scale_u)),link_origin_delta_um=diff_link['translation_norm_m']*1e6,
            link_rotation_delta_urad=diff_link['rotation_rad']*1e6,
            raw_mesh_origin_delta_um=diff_mesh['translation_norm_m']*1e6,
            raw_mesh_rotation_delta_urad=diff_mesh['rotation_rad']*1e6,
            max_corresponding_mesh_vertex_world_delta_um=None if max_world_diff is None else max_world_diff*1e6,
            native_vs_analytical_urdf_translation_um=z['native_vs_analytical_URDF_fk_difference']['translation_norm_m']*1e6,
            native_vs_analytical_urdf_rotation_urad=z['native_vs_analytical_URDF_fk_difference']['rotation_rad']*1e6))
    wrist=detail['Grasp_base']
    inputs=[a.mujoco,a.native,a.baseline_urdf,a.aligned_urdf]
    camera={}
    if a.measured_camera:
        e=data(a.measured_camera);inputs.append(a.measured_camera)
        need(e['derived_asset']['sha256']==WRIST_BYTES_MEASURED
             and e['original_asset']['sha256']==WRIST_BYTES_ORIGINAL,'Wrist source provenance differs')
        raw,nv=stl(a.asset_dir/'Grasp_base.STL')
        _,mv=stl(a.asset_dir/'Grasp_base_measured_camera.STL')
        xyz_diff=np.linalg.norm(mv-nv,axis=2)
        need(int(np.sum(np.any(xyz_diff>0.,axis=1)))==e['camera_triangles_moved'],'Camera triangle count differs')
        camera=dict(camera_triangles_moved=e['camera_triangles_moved'],
                   forward_angle_change_deg=e['forward_angle_change_deg'],mount_source=e['mounting_source'],
                   source_nominal=ref(a.asset_dir/'Grasp_base.STL',a.root),
                   limitations=e['limitations'],largest_measured_vs_nominal_local_vertex_m=float(xyz_diff.max()))
    need(a.compiled_receipt is not None and a.compiled_arrays is not None,
         'MISSING_FULL_P0_WRIST_DATA')
    cb, arrays =data(a.compiled_receipt),a.compiled_arrays
    inputs.extend((a.compiled_receipt,arrays))
    need(cb['status']=='COMPILED_COLLISION_GEOMETRY_PASS' and cb['source_run_id']==m['source_run_id']
         and cb['source_step']==m['source_step'] and cb['simulation_time_s']==m['simulation_time']
         and cb['state_qpos_exact'] and cb['physics_steps']==cb['data_ctrl_writes']==0
         and cb['active_geom']['geom_id']==wrist['mj_geom_id']
         and any(x['path']==arrays.name and x['sha256']==sha(arrays) for x in cb['outputs']),
         'WRIST_P0_ATTESTATION_DIFFERENT')
    cp=t(cb['active_geom']['world_T_compiled_geom'])
    wd=t(wrist['native_collision_mesh_world_transform'])
    with np.load(arrays,allow_pickle=False) as z:
        cxyz=z['compiled_mesh_vert']; tri=z['compiled_mesh_face']
        rg=z['raw_measured_triangles_link6']
        _,rstl=stl(a.asset_dir/'Grasp_base_measured_camera.STL')
        need(np.array_equal(rstl,rg) and len(tri)==len(rg) and tri.min()>=0 and tri.max()<len(cxyz),
             'WRIST_RAW_COMPILED_ORDINAL_SOURCE_DIFFERS')
        pairs=cxyz[tri].reshape(-1,3)
        wp=np.asarray(rg,dtype=float).reshape(-1,3)
        wrist['direct_compiled_surface_vs_native_triangle_upper_m']=distance_interval_upper(
            interval_world_transform(pairs,cp),interval_world_transform(wp,wd))
        wrist['direct_compiled_surface_vs_native_triangle_actual_max_m']=float(np.linalg.norm(
            pairs@cp[:3,:3].T+cp[:3,3]-(wp@wd[:3,:3].T+wd[:3,3]),axis=1).max())
    compiled=dict(active_geom=cb['active_geom'],status=cb['status'],receipt=ref(a.compiled_receipt,a.root),
                  arrays=ref(arrays,a.root),centering_identity_scope='full corresponding wrist triangles only, not hull')
    bounds={k:v['matched_triangle_surface_displacement_envelope_m'] for k,v in detail.items()}
    bounds['Grasp_base']=max(bounds['Grasp_base'],wrist['direct_compiled_surface_vs_native_triangle_upper_m'])
    largest=sorted(bounds.values())[-2:]
    write(a.output/'fk_mesh_crosscheck.json',dict(
        status='PASS_FOR_NATIVE_TRIANGLE_REPRESENTATION',triangle_representation_preflight='PASS',
        cross_engine_interchangeability='NOT_CLAIMED',
        tested_both_fingers_bit_exact=True, original_urdf_mimic_removed_then_collision_resource_only=True,
        source_run_id=m['source_run_id'],source_step=m['source_step'],simulation_time=m['simulation_time'],
        original_mechanical_qpos_preserved=True,materialized_exact_native_RobotState=True,
        zero_step_fk_from_mujoco=True,collision_check_executed=False,nonzero_motion_authority=False,
        no_equivalence_threshold_used=True, sources=[ref(p,a.root) for p in inputs],
        signed_envelope=dict(robot_world_global_m=max(bounds.values()),self_global_m=float(np.nextafter(sum(largest),np.inf)),
          per_link_m=bounds, wrist_compiled_surface_centering_included=True,
          assumptions='identical authored triangular surfaces (including a direct compiled wrist-surface interval); world scene transforms must also match exactly; paired vertices and common barycentric weights',
          interpretation='Compare positive native minima to a per-representation numerical uncertainty envelope. Does not cover convex hull/triangle model form or FCL solver error.',
          collision_precedence='A native collision is an actual native rejection. A near-clearance result or absent usable distance cannot serve as evidence of cross-engine clearance. Hull-selected faces/semantics are separate.'),
        compiled_state_readback=detail,wrist_camera_archive=camera,mujoco_wrist_compiled_evidence=compiled))
    p=a.output/'fk_mesh_crosscheck.csv'
    with p.open('x',encoding='utf-8',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(fk_rows[0]))
        w.writeheader();w.writerows(fk_rows)


if __name__=='__main__':
    c=argparse.ArgumentParser(description=__doc__)
    c.add_argument('--root',type=Path,required=True)
    for x in ('mujoco','native','baseline-urdf','aligned-urdf','asset-dir','output'):
        c.add_argument('--'+x,type=Path,required=True)
    c.add_argument('--measured-camera',type=Path)
    c.add_argument('--compiled-receipt',type=Path,required=True)
    c.add_argument('--compiled-arrays',type=Path,required=True)
    compare(c.parse_args())
