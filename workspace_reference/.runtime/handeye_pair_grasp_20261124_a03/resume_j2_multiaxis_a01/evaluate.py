"""Comparisons of reference shapes and independent following bands. No device access."""
import itertools,json,math
from pathlib import Path
import numpy as np
import yaml
from scipy.optimize import minimize
from alicia_flexible_grasp.robot.observation_path_guard import observation_tracking_error_bounds
import analyze as a
p=a.wt/'src/real-arm/alicia_d_driver/config/controllers.yaml'
cfg=yaml.safe_load(p.read_text());constraints=cfg['alicia_arm_controller']['constraints'] if 'alicia_arm_controller' in cfg else next(v['constraints'] for v in cfg.values() if isinstance(v,dict) and 'constraints'in v)
names=['Joint%d'%j for j in range(1,7)]
band=observation_tracking_error_bounds(constraints,names)
bits=np.array(list(itertools.product([-1.,1.],repeat=6)))
old=a.parent/'shift_a01_route'
near=json.loads((old/'closest_robust_candidate.json').read_bytes())
optical=json.loads((old/'camera_nearest.json').read_bytes())
qa=np.radians(near['terminal']['q_deg']);qc=np.radians(optical['q_deg'])
def witness(q,k,threshold):
    def sample(t):
        # Only real URDF-limit-compatible configurations are witnesses.
        v=np.clip(q[None]+t*bits*band,a.fk.limits[:,0],a.fk.limits[:,1]);ev=a.values(v)
        i=ev[:,k].argmin();return v[i],ev[i]
    v,V=sample(1.);w=dict(full_band_witness_delta_deg=np.degrees(v-q).tolist(),full_band_witness_px_mm_mm=V.tolist())
    if V[k]<threshold and sample(0.)[1][k]>=threshold:
        lo=0.;hi=1.
        for _ in range(24):
            mid=(lo+hi)/2
            if sample(mid)[1][k]<threshold:hi=mid
            else:lo=mid
        v,V=sample(hi)
        w.update(first_crossing_along_checked_rays_deg=float(np.max(np.degrees(band*hi))),crossing_delta_deg=np.degrees(v-q).tolist())
    return w
def endpoint(q):
    return dict(nominal=a.describe(q),frame=witness(q,0,20.),depth=witness(q,1,120.),clearance=witness(q,2,20.))
R=dict(geometry=str(a.geometry_file),geometry_sha256=a.sha(a.geometry_file.read_bytes()),controller=str(p),controller_sha256=a.sha(p.read_bytes()),controller_declared_joint_band_rad=band.tolist(),controller_declared_joint_band_deg=np.degrees(band).tolist(),actual=endpoint(a.q0),exact=endpoint(a.qb),joint_near=endpoint(qa),camera_near=endpoint(qc))
a.save('endpoint_band_witnesses.json',R)
print('band',np.degrees(band[0]),'current',R['actual'],flush=True)
from alicia_flexible_grasp.robot.observation_path_guard import ObservationSupportBox
from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry
from line_bounds import leg
gripper=GripperGeometry(.05,.002,np.array([.0434,.0286,.06]),np.array([.1175,.155,.0774]),.020)
n=a.normals[0]
box=ObservationSupportBox(a.fk,gripper,a.g['accepted_positions_rad'][6],n,-n@a.br[0,:3,3])
preserved=box.check(a.q0-band,a.q0+band)
assert not preserved['ok']
R['static_support_at_source_with_20mm_using_original_implementation']=preserved
a.save('endpoint_band_witnesses.json',R)
print('source original',preserved,flush=True)
def segment_stats(Q):
    segments=[leg(l,r) for l,r in zip(Q,Q[1:])]
    mn=np.min([seg['whole_segment_lower'] for seg in segments],axis=0)
    return dict(vertices_deg=np.degrees(Q).tolist(),continuous_lower_px_mm_mm=mn.tolist(),legs=segments)
all_routes={}
mid=a.mid_old
for label,end in [('exact',a.qb),('joint_near',qa),('camera_near',qc)]:
    opts={'direct':[a.q0,end],'existing_mid':[a.q0,mid,end]}
    # Choose at most two intermediate previously certified reference stations.
    qs=np.array([q['q_deg'] for q in near['steps']])
    candidates=qs[13:132:5]
    best=(-np.inf,None)
    for i,pa in enumerate(candidates):
        for pb in candidates[i+1:]:
            line=[a.q0,np.radians(pa),np.radians(pb),end]
            coarse=np.concatenate([a.values(l+np.linspace(0,1,12)[:,None]*(h-l)) for l,h in zip(line,line[1:])]).min(axis=0)
            metric=np.min((coarse-[20,120,20])/[1.,.6,.6])
            if metric>best[0]:best=(metric,line)
    opts['two_intermediate_archived_nominals']=best[1]
    all_routes[label]={name:segment_stats(line) for name,line in opts.items()}
    print(label,[(k,v['continuous_lower_px_mm_mm']) for k,v in all_routes[label].items()],flush=True)
    a.save('large_nominal_lines.json',all_routes)
