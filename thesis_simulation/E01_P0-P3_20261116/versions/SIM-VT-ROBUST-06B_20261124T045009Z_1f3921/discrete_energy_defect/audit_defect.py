"""Exact bounds for reference jumps and storage-envelope arithmetic on isolated algebraic test transitions.
No simulation step, elapsed simulation time, mutable ctrl, or chained state sequence.
"""
import csv
import hashlib
import json
import math
import os
import sys
from fractions import Fraction
from pathlib import Path

HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
PRE=ROOT.parent/'SIM-VT-ROBUST-06A_20261124T040129Z_2b6c20'
OLD=ROOT.parent/'SIM-VT-ROBUST-03A_20261123T061459Z_9b7d04'
os.environ['MUJOCO_GL']='disable'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return json.loads(p.read_bytes())
def dump(p,x):p.write_text(json.dumps(x,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
def csvout(p,rows):
    with p.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
def F(x):return Fraction.from_float(float(x))
cfg_entry=read(OLD/'restore_design/locked_inputs.json')['inputs']['runtime_configuration']
assert sha(Path(cfg_entry['path']))==cfg_entry['sha256']
cfg=read(Path(cfg_entry['path']))
sys.path[:0]=[cfg['mujoco_path'],cfg['python_user_site']]
import numpy as np
import mujoco as mj
def denied(*a,**k):raise AssertionError('This study contains no integrator')
for name in ('mj_step','mj_step1','mj_step2','mj_implicit','mj_RungeKutta','mj_Euler','mj_integratePos','mj_forward','mj_setState','mj_fwdActuation','mj_fwdAcceleration','mj_fwdConstraint'):
    if hasattr(mj,name):setattr(mj,name,denied)
assert mj.__version__=='3.2.3' and mj.get_mjcb_control() is None
xml=PRE/'audit/frozen_parent/models/stop_bench/model.xml'
S=read(ROOT/'soft_constraint_energy/whole_domain_storage.json')
assert sha(xml)==S['model_sha256']
source=read(PRE/'reachable_sets/reachable_set_model.json')
box=read(PRE/'local_safe_domain/local_safe_domain_certificate.json')['actual_q8_bounds']
path=PRE/'bench_trajectory/bench_path.npz'
assert sha(path)==S['path_sha256']
with np.load(path,allow_pickle=False) as z:refs=z['ref']
q0=refs[0].copy()
assert np.all(refs[:,1:]==q0[1:])
kg=F(90);w=max(F(q0[0])-F(box[0][0]),F(box[0][1])-F(q0[0]))
tv=Fraction(0)
refrows=[];bound=Fraction(0)
for i in range(len(refs)):
    if i:tv+=abs(F(refs[i,0])-F(refs[i-1,0]))
    rho=F(refs[i,0])-F(q0[0])
    positive=kg*w*tv+kg*rho*rho/2
    recentered=kg*w*(tv+abs(rho))
    bound=max(bound,recentered)
    refrows.append(dict(last_accepted_index=i,TV_prefix_rad=float(tv),rho_rad=float(rho),
                        signed_W_to_moving_potential_upper_J=float(np.nextafter(float(positive),np.inf)),
                        signed_W_plus_recenter_upper_J=float(np.nextafter(float(recentered),np.inf))))
csvout(HERE/'reference_work_all_prefixes.csv',refrows)
prebar=F(source['boundary_J_after_arithmetic_reserve'])
newrem=float(np.nextafter(float(prebar-bound),-np.inf))
# Create two scratch buffers so that evaluating a proposed successor position as an FK
# argument never overwrites the mathematical test's input. There is no simulation clock update.
m=mj.MjModel.from_xml_path(str(xml));d=mj.MjData(m);d2=mj.MjData(m)
h=m.opt.timestep;kp=m.actuator_gainprm[:,0].copy();D=-m.actuator_biasprm[:,2].copy()
assert np.array_equal(kp,[90,90,90,70,70,45,200,200]) and np.array_equal(D,[12,12,12,10,10,7,7,7])
assert list(m.jnt_type)==[3]*6+[2]*2 and not np.any(m.opt.wind) and not m.opt.viscosity and not m.opt.density
assert np.all(m.dof_damping==0) and np.all(m.dof_armature==0) and m.na==m.nplugin==0
J=np.r_[np.zeros(6),1.,1.]
def static_coefficients(q,v,data):
    data.qpos[:]=q;data.qvel[:]=v
    mj.mj_fwdPosition(m,data);mj.mj_fwdVelocity(m,data)
    M=np.empty((8,8));mj.mj_fullM(m,M,data.qM)
    assert data.ncon==0 and data.nefc==1 and np.array_equal(data.efc_J,J)
    Ug=-np.sum(m.body_mass[:,None]*data.xipos*m.opt.gravity)
    # Fixed world bodies contribute identical constants; sum moving links only to avoid cancellation.
    ids=m.jnt_bodyid
    Ug=-np.sum(m.body_mass[ids,None]*data.xipos[ids]*m.opt.gravity)
    return M,float(Ug)
def probe(tag,q,v):
    M,U=static_coefficients(q,v,d)
    spring=kp*(q0-q)
    tau=np.clip(spring-D*v,m.actuator_forcerange[:,0],m.actuator_forcerange[:,1])
    free=tau+d.qfrc_passive-d.qfrc_bias
    z=np.linalg.solve(M,J)
    A=float(J@z)
    lam=(float(d.efc_aref[0])-float(z@free))/(A+float(d.efc_R[0]))
    # Offline symbolic one-step map evaluation, written only into Python arrays.
    dv=h*np.linalg.solve(M+h*np.diag(D),free+J*lam)
    v1=v+dv
    q1=q+h*v1
    assert np.all(q1>=np.asarray(box)[:,0]) and np.all(q1<=np.asarray(box)[:,1])
    M1,U1=static_coefficients(q1,v1,d2)
    dT=.5*(v1@M1@v1-v@M@v)
    Usp=.5*sum(kp*(q1-q0)**2)-.5*sum(kp*(q-q0)**2)
    mech=float(dT+(U1-U)+Usp)
    k0,k1=S['k_position_N_m']
    e0=float(J@q);e1=float(J@q1)
    dslo=.5*(k0*e1**2-k1*e0**2)
    dshi=.5*(k1*e1**2-k0*e0**2)
    return dict(input=tag,q8=q.tolist(),v8=v.tolist(),e_m=e0,e_image_m=e1,
                algebraic_q_image=q1.tolist(),algebraic_v_image=v1.tolist(),kinetic_delta_J=float(dT),
                gravity_delta_J=U1-U,spring_delta_J=float(Usp),mechanical_delta_J=mech,
                storage_delta_lower_J=dslo,storage_delta_upper_J=dshi,
                extended_defect_lower_diagnostic_J=mech+dslo,extended_defect_upper_diagnostic_J=mech+dshi,
                solver_lambda_mathematical_N=lam,algebraic_linear_residual_N=float(np.linalg.norm((M+h*np.diag(D))@(dv/h)-free-J*lam,np.inf)),
                native_roundoff_and_iterate_error_bound_J=None)
# These are independently selected configurations. Each starts afresh; no output is fed back.
cases=[probe('actual_defined_start_reference',q0,np.zeros(8))]
for arm,delta in [('center',np.zeros(6)),('scaled_low',-.5*np.array([.015,.018,.020,.015,.016,.016])),
                  ('scaled_high',.5*np.array([.015,.018,.020,.015,.016,.016]))]:
 for e0 in [-.001,0.,.001]:
  for speed in [-.05,-.005,0.,.005,.05]:
    q=q0.copy();q[:6]+=delta;q[6:]+=e0/2
    v=np.r_[np.zeros(6),speed,speed]
    cases.append(probe(arm+' e '+str(e0)+' slider_speed '+str(speed),q,v))
assert d.time==d2.time==0 and np.all(d.ctrl==0) and np.all(d2.ctrl==0)
dump(HERE/'isolated_map_diagnostics.json',dict(scope='independent mathematical evaluations with frozen coefficients; not a plant trajectory or machine-error guarantee',
     physical_trials=0,physics_steps=0,static_input_count=len(cases),records=cases))
sourceroot=ROOT/'native_discrete_model/upstream_3.2.3/src/engine'
result=dict(status='BLOCKED',route='A discrete energy',uniform_position_storage_in_actual_geometry='PASS_REAL_ARITHMETIC',
   reference_work_all_247_prefixes='PASS_CONDITIONAL_ON_REMAINING_IN_BOX_UNTIL_FIRST_EXIT',max_signed_work_plus_recenter_J=float(np.nextafter(float(bound),np.inf)),
   reference_work_positive_total_distinct_from_native_positive_defect=True,arithmetic_source='exact Fractions of stored binary64 controls and geometric endpoints; final upward-rounded',
   old_native_target_J=read(PRE/'reachable_sets/native_error_budget_target.json')['remaining_J'],
   recomputed_conditional_target_J=newrem,old_face_barrier_including_reserve_J=float(prebar),
   assumed_native_positive_defect_J=None,positive_defect_0_to_last_reference_J=None,cumulative_until_actual_settle_and_finite_hold_J=None,
   first_reference_fixed_mathematical_image=cases[0],
   numerical_diagnostic_lower_min_J=min(c['extended_defect_lower_diagnostic_J'] for c in cases),numerical_diagnostic_upper_max_J=max(c['extended_defect_upper_diagnostic_J'] for c in cases),
   candidate_violation='no actual reachable trajectory counterexample. Samples are not initial-state reachable evidence.',
   unresolved=['float64 + warmstart Newton scalar primal residual and M and modified-mass factor/solve residual on the reachable set',
               'sum of positive cross work from -J a_free/(A+R) and derivative of S along arm/opening coordinate',
               'discrete storage secant/velocity ordering, varying M and gravity curvature along the step; saturation and velocity bounds',
               'validated finite arm and finger settling and hold horizon, and wall deadline'],
   sources={p:sha(sourceroot/p) for p in ['engine_core_constraint.c','engine_forward.c','engine_derivative.c','engine_solver.c']},
   readbacks={'storage_sha256':sha(ROOT/'soft_constraint_energy/whole_domain_storage.json'),'reference_csv_sha256':sha(HERE/'reference_work_all_prefixes.csv'),
              'static_images_sha256':sha(HERE/'isolated_map_diagnostics.json')},physical_steps=0,control_dispatches=0)
dump(HERE/'route_A_certificate.json',result)
print('Reference and remaining J',result['max_signed_work_plus_recenter_J'],newrem)
print('Rest mathematical e and defect J',cases[0]['e_image_m'],cases[0]['extended_defect_lower_diagnostic_J'],cases[0]['extended_defect_upper_diagnostic_J'])
print('Maximum diagnostic lower',max((c['extended_defect_lower_diagnostic_J'],c['input']) for c in cases))
