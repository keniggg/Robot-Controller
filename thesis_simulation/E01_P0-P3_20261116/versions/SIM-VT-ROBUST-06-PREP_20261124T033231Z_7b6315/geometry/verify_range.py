"""Static MuJoCo kinematics and FCL triangle queries for the dedicated bench.
Run with /usr/bin/python3 -B geometry/verify_range.py. No physical control interface.
"""
import csv
import itertools
import json
import os
import shlex
import site
import struct
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
from build_bench import BOUNDARY, GEOM, OUTPUT, REAP, XML, dump, sha, verified

os.environ['MUJOCO_GL'] = 'disable'
runtime = json.loads(verified(REAP,'configs/observation_vision.json').read_text())
sys.path.insert(0,runtime['mujoco_path'])
site.addsitedir(runtime['python_user_site'])
import mujoco as mj
import numpy as np
assert mj.__version__ == '3.2.3' and mj.get_mjcb_control() is None
assert sys.byteorder=='little'
m = mj.MjModel.from_xml_path(str(XML))
src = mj.MjModel.from_xml_path(str(verified(REAP,'models/frozen_scene/model.xml')))
d = mj.MjData(m)
assert m.nq==m.nv==m.nu==8 and m.neq==1 and m.nmocap==0 and m.opt.timestep==.002
assert np.array_equal(m.eq_data[0,:5],[0,-1,0,0,0]) and np.array_equal(m.eq_obj1id,[6]) and np.array_equal(m.eq_obj2id,[7])
srdf = ET.parse(verified(REAP,'models/research/alicia_original.srdf'))
exclude = {frozenset((a.get('link1'),a.get('link2'))) for a in srdf.iter('disable_collisions')}
sc = json.loads((OUTPUT/'scene_contract.json').read_text())
seed = 606
ids=[i for i in range(m.ngeom) if m.geom_contype[i] or m.geom_conaffinity[i]]
mesh_type = int(mj.mjtGeom.mjGEOM_MESH)
robot=[g for g in ids if m.geom_type[g]==mesh_type]
def label(g):
    if g in robot:
        return m.mesh(int(m.geom_dataid[g])).name
    return m.geom(g).name
labels=[label(g) for g in ids]
def collect(p,rows):
    with p.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
def vertices(g):
    mesh=int(m.geom_dataid[g]); start=int(m.mesh_vertadr[mesh]); count=int(m.mesh_vertnum[mesh])
    return m.mesh_vert[start:start+count]
def triangles(g):
    mesh=int(m.geom_dataid[g]); start=int(m.mesh_faceadr[mesh]); count=int(m.mesh_facenum[mesh])
    return m.mesh_face[start:start+count]
def relation(i,j):
    a,b=labels[i],labels[j];g,h=ids[i],ids[j]
    if g not in robot and h not in robot:return 'stationary_environment_pair'
    if frozenset((a,b))==frozenset(('base_link','fixed_base_mount_geom')):return 'fixed_base_to_its_mount'
    if frozenset((a,b)) in exclude:return 'archived_SRDF_disable_collisions'
    if g in robot and h in robot and m.geom_bodyid[g]==m.geom_bodyid[h]:return 'same_rigid_body'
    return 'must_check'
roster=[dict(i=i,j=j,a=labels[i],b=labels[j],relation=relation(i,j)) for i,j in itertools.combinations(range(len(ids)),2)]
pairs=[(r['i'],r['j']) for r in roster if r['relation']=='must_check']
collect(GEOM/'pair_roster.csv',roster)
# Verify the unchanged robot using both compiled models including servos and measured camera.
checks={}
for field,n in (('jnt_axis',8),('jnt_range',8),('jnt_pos',8),('body_pos',9),('body_quat',9),
                ('body_mass',9),('body_inertia',9),('actuator_ctrlrange',8),('actuator_forcerange',8),
                ('actuator_gainprm',8),('actuator_biasprm',8),('actuator_trnid',8),
                ('geom_friction',21),('geom_contype',21),('geom_conaffinity',21),('geom_solref',21),
                ('geom_solimp',21),('geom_gap',21),('geom_margin',21),('geom_pos',21),('geom_quat',21),
                ('eq_data',1),('cam_pos',1),('cam_quat',1),('cam_intrinsic',1),('exclude_signature',1)):
    checks[field]=bool(np.array_equal(getattr(m,field)[:n],getattr(src,field)[:n]))
for field in ['gravity','timestep','integrator','solver','iterations']:
    checks['opt.'+field]=bool(np.array_equal(getattr(m.opt,field),getattr(src.opt,field)))
oldmount=src.geom('fixed_base_mount_geom').id;newmount=m.geom('fixed_base_mount_geom').id
for field in ['geom_pos','geom_quat','geom_size','geom_type','geom_contype','geom_conaffinity','geom_friction']:
    checks['mount.'+field]=bool(np.array_equal(getattr(m,field)[newmount],getattr(src,field)[oldmount]))
assert all(checks.values()),[k for k,v in checks.items() if not v]
dump(GEOM/'compiled_identity.json',{'mujoco':mj.__version__,'method':'exact array equality','checks':checks})
# With joint pivots at the body origins and revolute axes of unit norm, a rotation
# cannot increase a vector norm. Sum offsets to enclose each collision vertex.
assert np.all(m.jnt_pos==0) and np.allclose(np.linalg.norm(m.jnt_axis,axis=1),1.,rtol=0,atol=1e-15)
reach=[]
for g in robot:
    body=int(m.geom_bodyid[g]);s=0.; slide=0.
    while body:
        s+=float(np.linalg.norm(m.body_pos[body]))
        for j in range(int(m.body_jntadr[body]),int(m.body_jntadr[body]+m.body_jntnum[body])):
            if int(m.jnt_type[j])==int(mj.mjtJoint.mjJNT_SLIDE):
                slide+=float(max(abs(m.jnt_range[j]-m.qpos0[m.jnt_qposadr[j]])))
        body=int(m.body_parentid[body])
    origin=float(np.linalg.norm(m.geom_pos[g]));radius=float(np.linalg.norm(vertices(g).astype('f8'),axis=1).max())
    bound=s+slide+origin+radius
    reach.append(dict(geom=label(g),chain_origin_offsets_m=s,max_slide_m=slide,geom_origin_m=origin,
                      furthest_vertex_m=radius,reach_upper_m=bound,boundary_gap_lower_m=BOUNDARY-bound))
collect(GEOM/'reachable_boundary.csv',reach)
maxreach=max(r['reach_upper_m'] for r in reach)
assert maxreach<BOUNDARY-.01
urdf=ET.parse(verified(REAP,'models/research/observed_state_measured_camera_collision.urdf'))
jr=[]
for j in range(8):
    nm=m.joint(j).name; doc=urdf.find(f".//joint[@name='{nm}']/limit")
    row=dict(joint=nm,unit='rad' if j<6 else 'm',mj_lo=m.jnt_range[j,0],mj_hi=m.jnt_range[j,1],
             urdf_lo=float(doc.get('lower')),urdf_hi=float(doc.get('upper')),
             ctrl_lo=m.actuator_ctrlrange[j,0],ctrl_hi=m.actuator_ctrlrange[j,1],urdf_velocity=float(doc.get('velocity')),
             urdf_acceleration='unavailable',urdf_effort=float(doc.get('effort')),mimic='left = -right nominal' if j>=6 else '')
    assert np.array_equal(m.jnt_range[j],[row['urdf_lo'],row['urdf_hi']])
    jr.append(row)
collect(GEOM/'joint_limits.csv',jr)
# One confirmed nonallowed collision at a joint- and mimic-legal state disproves full-domain clearance.
rng=np.random.default_rng(seed)
q0=np.array(sc['bench_static_inspection_q8'])
source_actual=np.array(sc['historical_actual_q8_metadata'])
def forward(q):
    d.qpos[:]=q
    mj.mj_fwdPosition(m,d)
    assert d.time==0 and np.all(d.ctrl==0) and np.all(d.qvel==0)
def contacts():
    return [dict(geom1=label(int(c.geom1)),geom2=label(int(c.geom2)),signed_dist_m=float(c.dist))
            for c in d.contact]
def prohibited(cs):
    return [c for c in cs if frozenset((c['geom1'],c['geom2'])) in pairnames]
pairnames={frozenset((labels[i],labels[j])) for i,j in pairs}
for index in range(512):
    a=rng.uniform(m.jnt_range[:6,0],m.jnt_range[:6,1]);f=rng.uniform(0,.025)
    bad=np.r_[a,-f,f]; forward(bad)
    hits=prohibited(contacts())
    if any(c['signed_dist_m']<-.001 for c in hits):break
else:raise RuntimeError('No static witness in fixed search budget')
assert np.all(bad >= m.actuator_ctrlrange[:,0]) and np.all(bad<=m.actuator_ctrlrange[:,1]) and bad[6]+bad[7]==0
# Rasterized homotopy gives reproducible static examples; no integration or path dispatch.
scan=[]
for u in np.linspace(0,1,101):
    q=(1-u)*q0+u*bad;forward(q);hs=prohibited(contacts())
    nearest=min(hs,key=lambda c:c['signed_dist_m']) if hs else {}
    scan.append(dict(fraction=u,q8_json=json.dumps(q.tolist()),n_disallowed_contact_records=len(hs),
                     geom1=nearest.get('geom1',''),geom2=nearest.get('geom2',''),
                     signed_contact_m=nearest.get('signed_dist_m',''),source='static joint interpolation'))
collect(GEOM/'static_interpolation.csv',scan)
sample={'reference':q0,'source_actual_geometry_only':source_actual,'counterexample':bad}
all_contacts={}
transforms={}
for pose,q in sample.items():
    forward(q)
    all_contacts[pose]=contacts()
    transforms[pose]=[np.r_[d.geom_xmat[g],d.geom_xpos[g]] for g in ids]
dump(GEOM/'mujoco_static_contacts.json',all_contacts)
with tempfile.TemporaryDirectory(prefix='fcl_',dir=str(GEOM)) as td:
    tmp=Path(td);shapes=tmp/'shapes';query=tmp/'query'
    with shapes.open('wb') as f:
        f.write(struct.pack('<i',len(ids)))
        for g in ids:
            if g in robot:
                v=vertices(g); t=triangles(g)
                f.write(struct.pack('<ii',len(v),len(t)));v.astype('<f8').tofile(f);t.astype('<i4').tofile(f)
            else:
                assert int(m.geom_type[g])==int(mj.mjtGeom.mjGEOM_BOX)
                f.write(struct.pack('<i3d',0,*(2*m.geom_size[g])))
    with query.open('w') as f:
        for pose in sample:
            f.write(pose+'\n')
            np.savetxt(f,transforms[pose],fmt='%.17g')
            f.write(str(len(pairs))+'\n');np.savetxt(f,pairs,fmt='%d')
    fl=shlex.split(subprocess.check_output(['pkg-config','--cflags','--libs','fcl'],text=True))
    subprocess.run(['c++','-O2',str(GEOM/'fcl_static.cpp'),'-o',str(tmp/'fcl_static')]+fl,check=True)
    proc=subprocess.run([str(tmp/'fcl_static'),str(shapes),str(query)],check=True,text=True,capture_output=True)
    fcl_version=subprocess.check_output(['pkg-config','--modversion','fcl'],text=True).strip()
    shape_sha=sha(shapes)
frows=list(csv.DictReader(proc.stdout.splitlines()))
for r in frows:
    r['geom_i']=labels[int(r['i'])];r['geom_j']=labels[int(r['j'])]
collect(GEOM/'static_fcl_pairs.csv',frows)
assert len(frows)==len(sample)*len(pairs)
summary={}
for pose in sample:
    rs=[r for r in frows if r['pose']==pose]
    cols=[r for r in rs if r['collision']=='1']
    closest=min(rs,key=lambda r:float(r['distance_m']))
    summary[pose]=dict(q8=sample[pose].tolist(),checked_pairs=len(rs),hits=len(cols),
                       colliding_pairs=[[r['geom_i'],r['geom_j']] for r in cols],
                       min_unsigned_fcl_distance_m=float(closest['distance_m']),
                       closest_pair=[closest['geom_i'],closest['geom_j']])
assert summary['counterexample']['hits'] and summary['reference']['hits']==0
out=dict(model_sha256=sha(XML),scene_contract_sha256=sha(OUTPUT/'scene_contract.json'),
         source_mjcf_sha256=sc['source_sha256'],mujoco=mj.__version__,fcl=fcl_version,
         fcl_backend='native FCL BVHModel OBBRSS double triangle surfaces and analytic Box; no PlanningScene/ROS',
         compiled_geometry_stream_sha256=shape_sha,immutable_fixture=True,inner_face_abs_m=BOUNDARY,
         furthest_robot_reach_upper_m=maxreach,min_outer_wall_gap_lower_m=BOUNDARY-maxreach,
         all_fixed_wall_envelope='PASS under full model position ranges even independent slider signs',
         internal_collision_free_full_travel='BLOCKED',certified_stop_overshoot_envelope='BLOCKED',
         seed=seed,witness_zero_based_index=index,states=summary,
         attempted_joint_path_executions=0,mujoCo_integration_steps=0,actuator_target_writes=0,
         simulation_time=0.0,control_dispatches=0,physical_trials=0,ros_connections=0)
dump(GEOM/'range_receipt.json',out)
print(json.dumps(out))
