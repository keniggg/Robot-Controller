"""Read the frozen MuJoCo 3.2.3 model and kinematic state, and export its compiled wrist mesh and graph."""
import argparse
import collections
import hashlib
import io
import json
import os
from pathlib import Path
import struct
import sys
import zipfile
import xml.etree.ElementTree as ET

MODEL_SHA='f2dc05fafac156151564496982ebadad54f828720a2fc76e673458cd1a8fae57'
SNAP_SHA='842f4a92b8be32bf86d3b13a89c1d37fd0b4742e0a0ba429d48b5a97977a090f'
MEASURED_SHA='07e4d4e1438f859511e38f6978e03347dda50ef204312dd1e5cfb4220f8036e7'
NOMINAL_SHA='ac32d9d5aada7ef2d49a76fefa06fc0c5262567488192020260bbce6475cff48'
ENGINE_LIB_SHA=None  # physical packaging pins the frozen library separately
BASELINE='SIM-VT-SETTLE-03_20261119T161332Z_970a5b_physical'
MESH_SHA={
    'base_link.STL':'32310d1b2a556da303235b6bb322cac9854ab942554993df50bc81dfc6e3751f',
    'Link1.STL':'00ebc589d18069853db01988083deddad2f8f4544df2c4cd10d5fc56da403cc8',
    'Link2.STL':'52720425532822c71f0c71c4372f3a198e21095b4238f2dac3cc75a4013ec740',
    'Link3.STL':'ac7a05ab3b75e8f244a28d0ca886338e45acd30e992f5489ae033573f590b62f',
    'Link4.STL':'d71631f2276387d6f096388edaabf2cf6b6ad081f78768ab72ad02cd31b33d07',
    'Link5.STL':'d96dc8d494f05feac03b1f22f749f951542dd521b1c8a3234646a2c1035f9f2c',
    'Link6.STL':'4a27d9c31bce70799bda15268007741ef18b0f929aa3d5e810f90edc51e940ac',
    'Link7.STL':'ff006151147d25c431d868fc6a0f46b96275690d30526d13c741ffe51ac6fcea',
    'Link8.STL':'fd49b1a4c9ecf39854d0de1ee3645239aae2427cca6ce7a24b195bf041c6098e',
    'Grasp_base.STL':NOMINAL_SHA,'Grasp_base_measured_camera.STL':MEASURED_SHA,
    'source_rgb_texture.png':'ee26edc2818d59c889f1acd0efae2e7f7f16925573f973209c2a345a84cca1fd',
}
SOURCES={
    'compiler_transform':'https://github.com/google-deepmind/mujoco/blob/3.2.3/src/user/user_mesh.cc#L1163-L1409',
    'compiler_mesh_graph':'https://github.com/google-deepmind/mujoco/blob/3.2.3/src/user/user_mesh.cc#L1449-L1656',
    'geom_pose_accumulation':'https://github.com/google-deepmind/mujoco/blob/3.2.3/src/user/user_objects.cc#L2566-L2583',
    'runtime_convex_support':'https://github.com/google-deepmind/mujoco/blob/3.2.3/src/engine/engine_collision_convex.c#L193-L292',
    'runtime_dispatch':'https://github.com/google-deepmind/mujoco/blob/3.2.3/src/engine/engine_collision_driver.c#L36-L48',
}

def require(x, reason):
    if not bool(x): raise ValueError(reason)

def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest()

def tf(np, r, t):
    z=np.eye(4); z[:3,:3]=np.asarray(r).reshape(3,3); z[:3,3]=t
    return z

def transform(T,V):
    return V @ T[:3,:3].T + T[:3,3]

def read_stl(np, path):
    b=path.read_bytes()
    count,=struct.unpack_from('<I',b,80)
    require(len(b)==84+count*50,'INVALID_STL:'+path.name)
    dtype=np.dtype([('n','<f4',(3,)),('v','<f4',(3,3)),('a','<u2')])
    return np.frombuffer(b,dtype=dtype,count=count,offset=84)['v'].copy()

def parse_graph(np, m, k, vertices):
    # Exact version-pinned graph layout of mjCMesh::MakeGraph/CopyGraph.
    a=int(m.mesh_graphadr[k])
    require(a>=0,'NO_COMPILED_HULL_GRAPH')
    n,f=map(int,m.mesh_graph[a:a+2])
    require(4<=n<=len(vertices) and f>=4,'HULL_INVALID_SIZE')
    g=m.mesh_graph[a:a+2+3*n+6*f].copy()
    require(len(g)==2+3*n+6*f,'HULL_GRAPH_TRUNCATED')
    end=min((int(x) for x in m.mesh_graphadr if x>a),default=len(m.mesh_graph))
    require(a+len(g)==end,'HULL_GRAPH_ADDRESS_BOUNDARY_MISMATCH')
    starts=g[2:2+n]
    support=g[2+n:2+2*n]
    adjacency=g[2+2*n:2+3*n+3*f]
    faces=g[2+3*n+3*f:].reshape(f,3)
    require(len(set(map(int,support)))==n and np.logical_and(support>=0,support<len(vertices)).all(),
            'HULL_VERTEX_IDENTITY')
    require(set(map(int,faces.flat))==set(map(int,support)),'HULL_FACE_SUPPORT_IDENTITY')
    neighbors=[]
    for i,left in enumerate(starts):
        right=int(starts[i+1]) if i+1<n else len(adjacency)
        part=adjacency[int(left):right]
        require(len(part)>=4 and part[-1]==-1 and np.logical_and(part[:-1]>=0,part[:-1]<n).all(),
                'HULL_ADJACENCY_INVALID')
        neighbors.append(set(map(int,part[:-1])))
    require(all(i in neighbors[j] for i,ns in enumerate(neighbors) for j in ns),'HULL_NONRECIPROCAL_GRAPH')
    lookup={int(v):i for i,v in enumerate(support)}
    compact=np.asarray([[lookup[int(j)] for j in row] for row in faces],dtype=np.int32)
    ec=collections.Counter(tuple(sorted((int(row[i]),int(row[(i+1)%3])))) for row in compact for i in range(3))
    require(all(v==2 for v in ec.values()) and n-len(ec)+f==2,'HULL_NOT_CLOSED_EULER2')
    return g,support.copy(),faces.copy(),compact,int(a),len(ec)

def deterministic_npz(np,path,arrays):
    with zipfile.ZipFile(path,'x',compression=zipfile.ZIP_DEFLATED,compresslevel=6) as z:
        for name in sorted(arrays):
            a=io.BytesIO(); np.lib.format.write_array(a,arrays[name],allow_pickle=False)
            meta=zipfile.ZipInfo(name+'.npy',date_time=(1980,1,1,0,0,0))
            meta.compress_type=zipfile.ZIP_DEFLATED
            z.writestr(meta,a.getvalue())

def main(a):
    require(os.environ.get('INTEGRATED_SANDBOX')=='1' or a.local_compile_only,
            'ORIGINAL_KERNEL_ISOLATION_REQUIRED')
    os.environ['MUJOCO_GL']='disable'
    sys.path.insert(0,str(a.mujoco_path))
    import mujoco as mj
    import numpy as np
    require(mj.__version__=='3.2.3','WRONG_MUJOCO_VERSION')
    require(sha(a.model)==MODEL_SHA and sha(a.state)==SNAP_SHA,'FROZEN_HASH_MISMATCH')
    assets={}
    for name,h in MESH_SHA.items():
        p=a.model.parent/('assets' if name.endswith('STL') else '.')/name
        require(sha(p)==h,'FROZEN_ASSET_CHANGED:'+name)
        assets[name]={'path':str(p),'sha256':h}
    snap=json.loads(a.state.read_bytes())
    require(snap['model_sha256']==MODEL_SHA and snap['source_run_id']==BASELINE
            and snap['source_step']==128 and snap['source_simulated_seconds']==.25600000000000017
            and snap['passed'],'SOURCE_MISMATCH')
    m=mj.MjModel.from_xml_path(str(a.model)); d=mj.MjData(m)
    ctrl_untouched=d.ctrl.tobytes()
    qpos=np.asarray(snap['qpos'],dtype=np.float64)
    full=np.asarray(snap['state'],dtype=np.float64)
    slots={}; off=0
    for name in ('TIME','QPOS','QVEL','ACT','WARMSTART','CTRL','QFRC_APPLIED','XFRC_APPLIED',
                 'EQ_ACTIVE','MOCAP_POS','MOCAP_QUAT','USERDATA','PLUGIN'):
        n=mj.mj_stateSize(m,getattr(mj.mjtState,'mjSTATE_'+name))
        slots[name]=full[off:off+n];off+=n
    require(off==len(full)==mj.mj_stateSize(m,mj.mjtState.mjSTATE_INTEGRATION)
            and qpos.tobytes()==slots['QPOS'].tobytes() and slots['TIME'].tolist()==[snap['source_simulated_seconds']],
            'INTEGRATION_VECTOR_BINDING')
    d.time=snap['source_simulated_seconds'];d.qpos[:]=qpos
    d.mocap_pos[:]=slots['MOCAP_POS'].reshape(d.mocap_pos.shape)
    d.mocap_quat[:]=slots['MOCAP_QUAT'].reshape(d.mocap_quat.shape)
    mj.mj_kinematics(m,d)
    require(d.ctrl.tobytes()==ctrl_untouched and d.qpos.tobytes()==qpos.tobytes()
            and d.time==snap['source_simulated_seconds'],'KINEMATICS_INPUT_CHANGED')
    def obj(kind,name):
        i=mj.mj_name2id(m,getattr(mj.mjtObj,'mjOBJ_'+kind),name)
        require(i>=0,'MISSING_'+kind+':'+name); return i
    def qrot(q):
        r=np.empty(9);mj.mju_quat2Mat(r,np.asarray(q,dtype=np.float64));return r.reshape(3,3)
    with a.model.open('rb') as handle: root=ET.parse(handle).getroot()
    xmesh=root.find("asset/mesh[@name='Grasp_base']")
    require(xmesh is not None and xmesh.get('file')=='Grasp_base_measured_camera.STL','MJCF_MESH_REFERENCE_MISMATCH')
    xlink=root.find(".//body[@name='Link6']")
    xgeoms=xlink.findall("geom[@mesh='Grasp_base']")
    require(len(xgeoms)==2 and all(e.get('pos','0 0 0')=='0 0 0'
              and e.get('quat','1 0 0 0')=='1 0 0 0' for e in xgeoms),'WRIST_AUTHORED_GEOM_POSE_UNEXPECTED')
    body=obj('BODY','Link6');mesh=obj('MESH','Grasp_base')
    gids=[i for i in range(m.ngeom) if int(m.geom_bodyid[i])==body and int(m.geom_dataid[i])==mesh
          and m.geom_type[i]==mj.mjtGeom.mjGEOM_MESH]
    enabled=[i for i in gids if int(m.geom_contype[i]) or int(m.geom_conaffinity[i])]
    require(len(gids)==2 and len(enabled)==1,'NOT_TWO_GEOMS_ONE_ACTIVE')
    vid=int(m.mesh_vertadr[mesh]);nv=int(m.mesh_vertnum[mesh]);fid=int(m.mesh_faceadr[mesh]);nf=int(m.mesh_facenum[mesh])
    v=m.mesh_vert[vid:vid+nv].copy();f=m.mesh_face[fid:fid+nf].copy()
    require(np.logical_and(f>=0,f<nv).all(),'COMPILED_FACE_INDICES_NOT_ASSET_LOCAL')
    graph,hvid,hfid,hface,ga,ne=parse_graph(np,m,mesh,v)
    T_world_link=tf(np,d.xmat[body],d.xpos[body])
    T_mesh=tf(np,qrot(m.mesh_quat[mesh]),m.mesh_pos[mesh])
    scales=m.mesh_scale[mesh]
    require(np.array_equal(scales,[1.,1.,1.]) and xmesh.get('refpos','0 0 0')=='0 0 0'
            and xmesh.get('refquat','1 0 0 0')=='1 0 0 0','NONTRIVIAL_MESH_SCALE_OR_REFERENCE')
    poses=[];matrices={}
    for i in gids:
        local=tf(np,qrot(m.geom_quat[i]),m.geom_pos[i])
        live=tf(np,d.geom_xmat[i],d.geom_xpos[i])
        rawlocal=local@np.linalg.inv(T_mesh)
        rawworld=live@np.linalg.inv(T_mesh)
        row=dict(geom_id=i,geom_dataid=int(m.geom_dataid[i]),body_id=body,contype=int(m.geom_contype[i]),
                 conaffinity=int(m.geom_conaffinity[i]),active_collision=(i in enabled),geom_group=int(m.geom_group[i]),
                 geom_pos=m.geom_pos[i].tolist(),geom_quat=m.geom_quat[i].tolist(),
                 geom_xpos=d.geom_xpos[i].tolist(),geom_xmat=d.geom_xmat[i].reshape(3,3).tolist(),
                 link6_T_compiled_geom=local.tolist(),world_T_compiled_geom=live.tolist(),
                 link6_T_raw_mesh=rawlocal.tolist(),world_T_raw_mesh=rawworld.tolist(),
                 T_mesh_compiler_offset=T_mesh.tolist(),world_T_link6=T_world_link.tolist(),
                 FK_matrix_roundtrip_max_abs=float(np.max(np.abs(T_world_link@local-live))),
                 expected_raw_origin_matrix_max_abs=float(np.max(np.abs(rawlocal-np.eye(4)))))
        poses.append(row);matrices[i]=(local,live)
    local,live=matrices[enabled[0]]
    lv=transform(local,v);wv=transform(live,v)
    raw=read_stl(np,a.model.parent/'assets'/'Grasp_base_measured_camera.STL')
    nominal=read_stl(np,a.model.parent/'assets'/'Grasp_base.STL')
    require(raw.shape==nominal.shape==(nf,3,3),'ORIGINAL_FACE_COUNT_OR_LAYOUT_CHANGED')
    # Index alignment is measured, not inferred from array shape: every face
    # entry is compared in source order and its actual largest residual kept.
    compared=np.linalg.norm(lv[f]-raw.astype(np.float64),axis=2)
    source_delta=np.linalg.norm(raw.astype(np.float64)-nominal.astype(np.float64),axis=2)
    change=np.any(raw!=nominal,axis=(1,2))
    require(int(change.sum())==3804,'EXPECTED_MEASURED_CAMERA_ORDINAL_FACE_SET_CHANGED')
    physics=graph[0]>=4
    out=a.output_dir
    if out is None:out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    out.mkdir(parents=True,exist_ok=True)
    obj_path=out/'mujoco_compiled_collision_hull.obj'
    with obj_path.open('x',encoding='ascii',newline='\n') as s:
        s.write('# MuJoCo 3.2.3 mesh_graph faces + stored vertex coordinates, baked in Link6 local frame.\n')
        s.write('# Diagnostic hull *surface*, not a replacement collision algorithm. SI meters. No rehull.\n')
        for x in lv[hvid]:s.write('v '+' '.join(format(float(z),'.17g') for z in x)+'\n')
        for x in hface:s.write('f '+' '.join(str(int(z)+1) for z in x)+'\n')
    # Independently parse exported text; decimal formatting must preserve all
    # resulting binary64 local coordinates, including exact vertex indexing.
    lines=obj_path.read_text().splitlines()
    ov=np.asarray([[float(z) for z in s.split()[1:]] for s in lines if s.startswith('v ')])
    of=np.asarray([[int(z)-1 for z in s.split()[1:]] for s in lines if s.startswith('f ')])
    require(ov.tobytes()==lv[hvid].tobytes() and np.array_equal(of,hface),'EXPORTED_OBJ_ROUNDTRIP_FAILED')
    array_path=out/'compiled_mesh_arrays.npz'
    deterministic_npz(np,array_path,{
        'compiled_mesh_vert':v,'compiled_mesh_face':f,'compiled_mesh_vert_link6':lv,'compiled_mesh_vert_world':wv,
        'hull_graph_raw':graph,'hull_vertex_indices':hvid,'hull_face_indices':hfid,
        'hull_vert_compiled':v[hvid],'hull_vert_link6':lv[hvid],'hull_vert_world':wv[hvid],
        'hull_face_compact':hface,'raw_measured_triangles_link6':raw,
        'raw_nominal_triangles_link6':nominal,'raw_measured_face_changed':change,
        'measured_vs_nominal_ordinal_vertex_delta_m':source_delta,'compiled_vs_raw_ordinal_vertex_delta_m':compared,
    })
    matched_hull_faces=len(set(tuple(sorted(map(int,t))) for t in f)&
                           set(tuple(sorted(map(int,t))) for t in hfid))
    receipt=dict(schema=1,status='COMPILED_COLLISION_GEOMETRY_PASS',source_step=snap['source_step'],
        simulation_time_s=d.time,source_run_id=snap['source_run_id'],source_urls=SOURCES,
        fresh_mujoco_kinematics_only=True,mujoco_version=mj.__version__,mj_step_calls=0,mj_forward_calls=0,
        physics_steps=0,actuator_target_writes=0,data_ctrl_writes=0,hardware_connections=0,
        state_qpos_exact=True, isolated_kernel=os.environ.get('INTEGRATED_SANDBOX')=='1',
        model={'path':str(a.model),'sha256':MODEL_SHA},snapshot={'path':str(a.state),'sha256':SNAP_SHA},assets=assets,
        active_geom=next(g for g in poses if g['active_collision']), wrist_geoms=poses,
        mesh=dict(name='Grasp_base',asset_id=mesh,xml_file=xmesh.attrib['file'],
          vertex_address=vid,face_address=fid,vertex_count=nv,face_count=nf,
          mesh_pos=m.mesh_pos[mesh].tolist(),mesh_quat=m.mesh_quat[mesh].tolist(),
          mesh_scale=scales.tolist(),xml_refpos=xmesh.get('refpos','0 0 0'),
          xml_refquat=xmesh.get('refquat','1 0 0 0')),
        geometry=dict(compiled_surface_vertex_count=nv,compiled_surface_face_count=nf,
          compiled_hull_support_vertex_count=len(hvid),compiled_hull_face_count=len(hface),
          compiled_hull_edge_count=ne,compiled_graph_address=ga,compiled_graph_int_count=len(graph),
          actual_use_3_2_3_mesh_support_graph=bool(physics),hull_face_vertex_ids_are_compiled_asset_local=True,
          face_graph_decoded_direct_no_rehull=True,compiled_mesh_surface_and_hull_equal=False,
          exact_indexed_triangle_overlap=matched_hull_faces,
          obj_local_coordinates_binary64_text_roundtrip=True,
          native_obj_loader_precision_verified=False,
          representation_equivalence_claimed=False,
          raw_measured_vs_nominal_ordinal_triangles_changed=int(change.sum()),
          raw_measured_vs_nominal_ordinal_max_vertex_delta_m=float(source_delta.max()),
          raw_measured_vs_compiled_link6_full_surface_same_ordinal_max_delta_m=float(compared.max()),
          measured_min_link6_m=raw.reshape(-1,3).min(axis=0).tolist(),measured_max_link6_m=raw.reshape(-1,3).max(axis=0).tolist(),
          hull_min_link6_m=lv[hvid].min(axis=0).tolist(),hull_max_link6_m=lv[hvid].max(axis=0).tolist()),
        outputs=[dict(path=array_path.name,sha256=sha(array_path)),dict(path=obj_path.name,sha256=sha(obj_path))])
    with (out/'compiled_collision_receipt.json').open('x',encoding='utf-8') as s:
        s.write(json.dumps(receipt,ensure_ascii=False,indent=2,allow_nan=False)+'\n')

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for n in ('model','state','mujoco-path'):
        p.add_argument('--'+n,type=Path,required=True)
    p.add_argument('--output-dir',type=Path)
    p.add_argument('--local-compile-only',action='store_true',help='pure no-step local reproducibility check')
    main(p.parse_args())
