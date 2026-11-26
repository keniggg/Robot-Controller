"""Independent, bounded static-file check of a returned MoveIt trajectory."""
import hashlib,itertools,json,types,yaml
import numpy as np
from scipy.optimize import minimize
import analyze as a
from alicia_flexible_grasp.robot.observation_path_guard import (
    segment_coefficients, _derivative_bound, observation_tracking_error_bounds, ObservationSupportBox)
from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry

planpath=a.geometry_file.parent.parent/'gen36_fault_pose_board_large_plan_20261124_a01/plan.json'
d=json.loads(planpath.read_bytes());plan=d['queries'][0];assert plan['code']==1
assert d['active_model_sha256']==a.fk.model_sha256
msgpath=planpath.parent/(plan['label']+'.rosmsg');assert a.sha(msgpath.read_bytes())==plan['trajectory_sha256']
cfg=yaml.safe_load((a.wt/'src/real-arm/alicia_d_driver/config/controllers.yaml').read_text());constraints=next(v['constraints'] for v in cfg.values() if isinstance(v,dict) and 'constraints'in v)
band=observation_tracking_error_bounds(constraints,plan['joint_names'])
points=[types.SimpleNamespace(**x) for x in plan['points']]
T=np.array([p.t_ns*1e-9 for p in points])
C=np.array([segment_coefficients(l,r,dt,6) for l,r,dt in zip(points,points[1:],np.diff(T))])
bits=np.array(list(itertools.product([-1.,1.],repeat=6)))
n=a.normals[0]
offset=-float(a.br[0,:3,3]@n)
gripper=GripperGeometry(.05,.002,np.array([.0434,.0286,.06]),np.array([.1175,.155,.0774]),.010)
gp=ObservationSupportBox(a.fk,gripper,a.g['accepted_positions_rad'][6],n,offset)
assert np.array_equal(gp.local,a.cad)
def nominal(k,s):
    return np.asarray(s)[...,None]**np.arange(6)@C[k].T
def clear(Q):
    F=a.batch_fk(Q)
    P=gp.local[None]@F[:,:3,:3].transpose(0,2,1)+F[:,None,:3,3]
    return (P@n+offset).min(axis=1)*1000
def witness(k,s,e):
    q=nominal(k,s);p=np.clip(q+e,a.fk.limits[:,0],a.fk.limits[:,1]);h=clear(p[None])[0]
    assert np.max(abs(e))<=max(band)+1e-10 and np.max(abs(p-q)-band)<1e-10
    assert abs(gp.enclosure(p,np.zeros(6))[1]*1000-h)<1e-9
    return dict(segment=k,fraction=s,path_time_seconds=float(T[k]+s*(T[k+1]-T[k])),nominal_deg=np.degrees(q).tolist(),realized_minus_nominal_deg=np.degrees(p-q).tolist(),point_inside_urdf=(p>=a.fk.limits[:,0]).all().item()and(p<=a.fk.limits[:,1]).all().item(),nominal_clearance_mm=clear(q[None])[0],witness_clearance_mm=h)
cand=[];nommin=1e9;ns=0
for k,coeff in enumerate(C):
    fractions=np.linspace(0,1,49);Q=nominal(k,fractions)
    X=np.clip(Q[:,None,:]+(bits*band)[None],a.fk.limits[:,0],a.fk.limits[:,1]).reshape(-1,6)
    A=clear(X).reshape(len(fractions),len(bits));i,j=np.unravel_index(np.argmin(A),A.shape)
    cand.append((float(A[i,j]),k,fractions[i],bits[j]*band))
    nommin=min(nommin,clear(Q).min());ns+=len(X)
kbest=sorted(cand,key=lambda x:x[0])[:4]
pre=witness(kbest[0][1],kbest[0][2],kbest[0][3])
s0=dict(path=str(planpath),plan_sha256=a.sha(planpath.read_bytes()),wire_sha=plan['trajectory_sha256'],source=str(a.geometry_file),source_sha256=a.sha(a.geometry_file.read_bytes()),band_rad=band.tolist(),duration_sec=float(T[-1]),knot_count=len(points),grid_points=ns,lowest_clip_corner_witness=pre,minimum_nominal_sampled_mm=nommin)
a.save('grid_scan.json',s0)
print('grid',round(nommin,4),'lowest',pre,flush=True)
rg=np.random.RandomState(781)
wins=[pre]
for _,k,s,e in kbest:
    def obj(v):return witness_fast(k,v)
    def witness_fast(k,v):
        orig=nominal(k,v[0]);q=np.clip(orig+v[1:],a.fk.limits[:,0],a.fk.limits[:,1]);return clear(q[None])[0]
    b=[(0.,1.)]+list(zip(-band,band))
    for e0 in [e]+[rg.uniform(-band,band) for i in range(3)]:
        opt=minimize(obj,np.r_[s,e0],method='L-BFGS-B',bounds=b,options=dict(maxiter=100,ftol=1e-15))
        wins.append(witness(k,opt.x[0],opt.x[1:]))
best=min(wins,key=lambda row:row['witness_clearance_mm']);s0['grid_and_optimized_min_witness']=best
s0['scope']='All six independent following errors. Sampling and optimization alone cannot certify clearance throughout the box.'
a.save('optimization.json',s0);print('optimized',best,flush=True)
