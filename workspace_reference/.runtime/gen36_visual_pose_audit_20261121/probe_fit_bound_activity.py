"""Offline optimizer-bound diagnostic. Never changes runtime or safety limits.

The frozen 21 training poses and residual are retained. Only the numerical
search box changes, once. This tests whether the earlier boundary solution
was constrained; it is not permission to deploy a larger correction.
"""
import json
from pathlib import Path
import sys
import numpy as np
from scipy.optimize import least_squares
sys.path.insert(0,'/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime')
import audit_joint_metric_identifiability as m
E=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/gen36_visual_relative_pose_20261121_a01')
frozen=E/'automatic_refit_results.json';d=json.loads(frozen.read_text())
model=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime/candidate_models/expanded_metric_20260929')
fk=m.MetricFk((model/'alicia_expanded_metric_candidate.urdf').read_text())
X0,digest=m.handeye(model/'d405_expanded_metric_candidate_eye_on_hand.yaml')
assert fk.sha=='7812d6b69e854ed9f37b4e3cbd813ecd53dab3504065b2d04d287abc6fd852e0'
assert digest=='637701accca5eb5042075c213c5e00e9b189d3cd7788d916c8c06bf89f7b1a0c'
rows=[dict(r,q=np.array(r['q']),C=np.array(r['C']),group=tuple(r['group']),fk=fk) for r in d['train']]
assert len(rows)==21 and all(r['role']=='training' for r in rows)
bound=np.array([50,50,50,15,15,15,15,15,15,15.])
plan=dict(reason='Previous X_tz and X_rz estimates reached numerical fitting bounds; diagnose whether residual is bound-driven.',
          frozen_input_sha256=m.hashlib.sha256(frozen.read_bytes()).hexdigest(),training_poses=len(rows),
          residual_unchanged=True,position_unit_mm=1,orientation_unit_deg=.1,
          search_bounds_abs=bound.tolist(),start=[0]*10,loss='linear',max_nfev=150,
          restrictions='No changed acceptance threshold, runtime model, URDF, camera, motion guard or hardware command. Do not approve a fit just because training residual decreases.',
          future_data_not_used_for_fitting=True,source_sha256=m.hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
with (E/'bound_activity_plan.json').open('x') as f:json.dump(plan,f,indent=2)
fun=lambda z:m.centered_residual(rows,X0,z,.1)
fit=least_squares(fun,np.zeros(10),bounds=(-bound,bound),jac='3-point',max_nfev=150,xtol=1e-10,ftol=1e-10,gtol=1e-10)
z=fit.x;X=X0.copy();X[:3,3]+=z[:3]*.001;X[:3,:3]=m.matrix(m.Rotation.from_rotvec(np.radians(z[3:6])))@X0[:3,:3]
previous=np.array(d['results']['handeye_joint_zeros']['z'])
result=dict(plan=plan,train=d['train'],results={'wide_search_diagnostic':dict(z=z.tolist(),T_tool_camera=X.tolist(),
    joint_offset_rad=np.r_[0,np.deg2rad(z[6:]),0].tolist(),training=m.metrics(rows,X0,z),
    at_bound=[n for n,x,b in zip(m.NAMES,z,bound) if abs(x)>=.99*b])},
    success=bool(fit.success),message=fit.message,nfev=int(fit.nfev),cost=float(fit.fun@fit.fun),
    previous_cost=float(fun(previous)@fun(previous)),jacobian_singular_values=np.linalg.svd(fit.jac,compute_uv=False).tolist(),
    runtime_changed=False,physical_commands=0,acceptance='NOT_APPROVED_NUMERICAL_DIAGNOSTIC')
with (E/'bound_activity_result.json').open('x') as f:json.dump(result,f,indent=2,allow_nan=False)
print(json.dumps({k:v for k,v in result.items() if k not in ['train','plan']},indent=2),flush=True)
