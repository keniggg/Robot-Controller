"""Whole-domain real-arithmetic bounds and point checks of an isolated soft equality.
No state transition, control write or native integration is used here.
"""
import csv
import hashlib
import json
import math
import os
import sys
from fractions import Fraction as F
from pathlib import Path

OUT = Path(__file__).resolve().parent
ROOT = OUT.parent
PRE = ROOT.parent/'SIM-VT-ROBUST-06A_20261124T040129Z_2b6c20'
OLD = ROOT.parent/'SIM-VT-ROBUST-03A_20261123T061459Z_9b7d04'
DEFECT = ROOT/'discrete_energy_defect'
os.environ['MUJOCO_GL']='disable'

def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def read(p):
    return json.loads(p.read_bytes())

def csvwrite(path,rows):
    with path.open('w',encoding='utf-8',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=rows[0]); writer.writeheader(); writer.writerows(rows)

def dump(p,data):
    p.write_text(json.dumps(data,indent=2,ensure_ascii=False,allow_nan=False)+'\n',encoding='utf-8')

def rational(x):
    return F.from_float(float(x))

def vec(a):
    return [rational(x) for x in a]

def dot(a,b):
    return sum((x*y for x,y in zip(a,b)),F(0))

def cross(a,b):
    return [a[(i+1)%3]*b[(i+2)%3]-a[(i+2)%3]*b[(i+1)%3] for i in range(3)]

def rotate(q,v):
    # Rotation on the real model with normalized compiled quaternion directions.
    w,*xyz=q
    c=cross(xyz,v)
    t=cross(xyz,c)
    return [v[k]+2*(w*c[k]+t[k])/dot(q,q) for k in range(3)]

def upper(v):
    return math.nextafter(float(v),math.inf) if hasattr(math,'nextafter') else float(np.nextafter(float(v), math.inf))

def lower(v):
    return -upper(-v)

def closed(rel):
    file=PRE/rel
    assert sha(file)+'  '+rel in (PRE/'SHA256SUMS').read_text().splitlines()
    return file

lock=read(OLD/'restore_design/locked_inputs.json')['inputs']
for tag in ('runtime_libmujoco.so.3.2.3','runtime_configuration','runtime___init__.py'):
    assert sha(Path(lock[tag]['path']))==lock[tag]['sha256']
cfg=read(Path(lock['runtime_configuration']['path']))
sys.path[:0]=[cfg['mujoco_path'],cfg['python_user_site'],'/usr/lib/python3/dist-packages']
import numpy as np
import mujoco as mj

def forbid(*args,**kwargs):
    raise AssertionError('Energy study only permits position, velocity and constraint operators')

for name in ('mj_step','mj_step1','mj_step2','mj_advance','mj_Euler','mj_implicit','mj_RungeKutta','mj_integratePos','mj_setState','mj_forward','mj_fwdActuation'):
    if hasattr(mj,name):
        setattr(mj,name,forbid)
assert mj.__version__=='3.2.3'
assert all(getattr(mj,'get_mjcb_'+n)() is None for n in ('control','passive','act_dyn','act_gain','act_bias','contactfilter','sensor'))
xml=closed('audit/frozen_parent/models/stop_bench/model.xml')
model=mj.MjModel.from_xml_path(str(xml))
data=mj.MjData(model)
geom=read(closed('local_safe_domain/local_safe_domain_certificate.json'))
domain=read(closed('local_safe_domain/local_safe_domain.json'))
budget=read(closed('reachable_sets/native_error_budget_target.json'))['remaining_J']
reference=np.array(domain['center'])
widths=np.array(domain['half_width_design'])
assert geom['n_pairs']==85 and geom['unresolved_cells']==0 and geom['limiting_geoms']==['base_link','Link8']
assert model.nv==model.nq==model.nu==8 and model.na==model.nplugin==0 and model.neq==1 and model.ntendon==0
assert np.all(model.dof_armature==0) and np.all(model.dof_frictionloss==0)
assert np.all(model.qpos0==0) and list(model.eq_data[0,:5])==[0,-1,0,0,0] and np.all(model.eq_active0)
assert model.eq_obj1id[0]==6 and model.eq_obj2id[0]==7 and np.array_equal(model.jnt_dofadr,np.arange(8))
assert list(model.jnt_type)==[int(mj.mjtJoint.mjJNT_HINGE)]*6+[int(mj.mjtJoint.mjJNT_SLIDE)]*2
assert not np.any(model.geom_margin) and not np.any(model.jnt_margin) and not np.any(model.jnt_pos)
assert np.all(reference-widths>model.jnt_range[:,0]) and np.all(reference+widths<model.jnt_range[:,1])
arm=[model.body('Link'+str(i)).id for i in range(1,7)]
sliders=[model.body('Link7').id,model.body('Link8').id]
parent=arm[-1]
assert np.all(model.body_parentid[sliders]==parent)
u=[];lever=[]
for i,b in enumerate(sliders,start=6):
    ori=vec(model.body_quat[b])
    axis=rotate(ori,vec(model.jnt_axis[i])); assert dot(axis,axis)==1
    com=rotate(ori,vec(model.body_ipos[b]))
    offset=[a+x-y for a,x,y in zip(vec(model.body_pos[b]),com,vec(model.body_ipos[parent]))]
    u.append(axis); lever.append(cross(offset,axis))
U=[sum(v) for v in zip(*u)]
D=[sum(v) for v in zip(*lever)]
q6=vec(model.body_iquat[parent])
dp=rotate([q6[0]]+[-x for x in q6[1:]],D)
invf=sum(1/rational(model.body_mass[b]) for b in sliders)
Alo=invf
Ahi=invf+dot(U,U)/rational(model.body_mass[parent])+sum(x*x/rational(i) for x,i in zip(dp,model.body_inertia[parent]))
# e_dot is a sum of two independent relative slider velocities.
# Its dual kinetic norm is A. The lower bound follows by holding all six hinges fixed.
# Upper bound follows from the two child translational and parent translational/angular kinetic terms.
w0=sum(vec(model.dof_invweight0[6:]))
dmin,dmax,impwidth,_,_=vec(model.eq_solimp[0])
h=rational(model.opt.timestep)
timeconst=max(rational(model.eq_solref[0,0]),2*h)
zeta=rational(model.eq_solref[0,1])
K=1/(dmax**2*timeconst**2*zeta**2)
B=2/(dmax*timeconst)
Rlo=(1-dmax)/dmax*w0;Rhi=(1-dmin)/dmin*w0
assert Rlo>F(1,10**15) and timeconst==2*h
klow=K*dmin/(Ahi+Rhi);khigh=K*dmax/(Alo+Rlo)
blo=B/(Ahi+Rhi);bhigh=B/(Alo+Rlo)
# The exact decimal SI coordinate bound also encloses round-off in endpoints.
maxe=F(16,1000)+F(1,10**16)
assert rational(geom['actual_q8_bounds'][6][1])+rational(geom['actual_q8_bounds'][7][1])<=maxe
assert -rational(geom['actual_q8_bounds'][6][0])-rational(geom['actual_q8_bounds'][7][0])<=maxe
# Close a conservative derivative bound over the entire coordinate box without mass-matrix sampling.
# Every rotating kinematic offset is bounded by its sum of component magnitudes. Sum over
# the actual chain of a body, including slider travel; this bounds both COM and joint positions
# relative to any ancestor hinge origin. The coefficients below use 1.5 SI for all such lengths.
bodylist=arm+sliders
def reach(b):
    total=sum(abs(c) for c in vec(model.body_ipos[b]))
    while b:
        total+=sum(abs(c) for c in vec(model.body_pos[b]))
        if b in sliders:
            j=6+sliders.index(b)
            total+=max(abs(rational(v)) for v in geom['actual_q8_bounds'][j])
        b=int(model.body_parentid[b])
    return total
L=F(3,2)
assert max(reach(b) for b in bodylist)<L
# For coordinate i, qdot_i is a difference of two bodies' angular velocities (or
# projected COM velocities with the parent angular contribution for a slider).
# Therefore (M^-1)_ii <= Ki from weighted Cauchy applied to 2T.
diag_bounds=[]
for b in arm:
    a=int(model.body_parentid[b])
    s=1/min(vec(model.body_inertia[b]))
    if a in arm:s+=1/min(vec(model.body_inertia[a]))
    diag_bounds.append(s)
for idx,b in enumerate(sliders):
    far=sum(abs(v) for v in vec(model.body_pos[b]))+sum(abs(v) for v in vec(model.body_ipos[b]))+sum(abs(v) for v in vec(model.body_ipos[parent]))
    far+=max(abs(rational(v)) for v in geom['actual_q8_bounds'][6+idx])
    s=1/rational(model.body_mass[b])+1/rational(model.body_mass[parent])+far**2/min(vec(model.body_inertia[parent]))
    diag_bounds.append(s)
minv=sum(diag_bounds)
# Jv six hinge column norms <=L; two slide columns <=1. Angular derivative of hinge
# column <=3L (axis derivative <=1 and difference of two point velocities <=2L).
# Slide-coordinate derivative of any hinge column <=1. Rotational Jw <=sqrt(6)<3.
# Loose integers give rigorous Frobenius bounds ||Jv||<=5, ||d_angle Jv||<=12,
# ||d_slide Jv||<=3, ||Jw||,||d_angle Jw||<=3, ||d_angle Iworld||<=2 Imax.
mj_total=sum(rational(model.body_mass[b]) for b in bodylist)
Ii=sum(max(vec(model.body_inertia[b])) for b in bodylist)
dMrot=120*mj_total+36*Ii
dMslide=30*mj_total
gradA=[minv*Ahi*dMrot]*6+[minv*Ahi*dMslide]*2
# In variables y=(qarm,c), c=(qR-qL)/2, e=qL+qR. dc shifts sliders (-1,+1).
grad_y=gradA[:6]+[gradA[6]+gradA[7]]
gradS=[maxe**2/2*K*dmax*a/(Alo+Rlo)**2 for a in grad_y]
# Along the path e->0 at fixed c and arm the entire segment is in the symmetric
# mathematical domain. More generally A bound here is global in pose; restrict energy
# modelling to the no-contact certified box. Outward endpoint arithmetic above includes ulps.
J=np.r_[np.zeros(6),1.,1.]
kp=model.actuator_gainprm[:,0];kd=-model.actuator_biasprm[:,2]
assert np.all(kp*(widths+np.r_[.00015,np.zeros(7)])<model.actuator_forcerange[:,1])
def probe(q,v,warm=0.):
    data.qpos[:]=q;data.qvel[:]=v
    # Warmstart changes here are synthetic solvent inputs on an independent scratch state.
    data.qacc_warmstart[:]=warm
    mj.mj_fwdPosition(model,data);mj.mj_fwdVelocity(model,data)
    assert data.ncon==0 and data.nefc==1 and np.array_equal(data.efc_J,J)
    M=np.zeros((8,8));mj.mj_fullM(model,M,data.qM);z=np.linalg.solve(M,J)
    A=float(J@z); reg=float(data.efc_R[0]); kb,db,imp,_=map(float,data.efc_KBIP[0])
    e=float(data.efc_pos[0]);de=float(J@v)
    assert np.isclose(reg,float(w0)*(1-imp)/imp) and np.isclose(kb,float(K)) and np.isclose(db,float(B))
    D=A+reg
    tau=np.clip(kp*(reference-q)-kd*v,model.actuator_forcerange[:,0],model.actuator_forcerange[:,1])
    bias=data.qfrc_bias.copy()
    a0=np.linalg.solve(M,tau-bias+data.qfrc_passive)
    pos=-kb*imp*e/D;damp=-db*de/D;free=-float(J@a0)/D
    # Native comparison only for zero applied actuator force (ctrl buffer never used or written).
    zero=-float(z@(data.qfrc_passive-bias))/D
    mj.mj_fwdAcceleration(model,data);mj.mj_fwdConstraint(model,data)
    exact0=pos+damp+zero
    residual=float(data.efc_force[0]-exact0)
    assert lower(Alo)<=A<=upper(Ahi) and abs(residual)<2e-6
    return dict(A_per_kg=A,R_per_kg=reg,imp=imp,k_N_per_m=kb*imp/D,b_Ns_per_m=db/D,
        e_m=e,de_m_s=de,F_position_N=pos,F_damping_N=damp,F_free_N=free,
        F_free_gravity_and_bias_N=float(z@bias)/D,F_free_servo_N=-float(z@tau)/D,
        F_free_bias_J2_N=float(z[1]*bias[1]/D),F_free_bias_J3_N=float(z[2]*bias[2]/D),
        native_zero_actuator_lambda_N=float(data.efc_force[0]),native_algebra_residual_N=residual,
        servo_damping_power_W=float((tau-kp*(reference-q))@v),
        residual_net_power_after_position_storage_W=(damp+free)*de,
        solver_iterations=int(data.solver_niter[0]),warmstart_argument_mixed_SI=float(warm))
rows=[]
for label,dx in [('center',np.zeros(6)),('J2_lo',-np.eye(6)[1]*widths[:6]),('J2_hi',np.eye(6)[1]*widths[:6]),
                 ('J3_lo',-np.eye(6)[2]*widths[:6]),('J3_hi',np.eye(6)[2]*widths[:6]),('arm_all_lo',-widths[:6]),('arm_all_hi',widths[:6])]:
    for cdelta in [-.005,0,.005]:
        for eps in [0.,.0002,.0006,.0025]:
            for sign in [-1,1] if eps else [1]:
                q=reference.copy();q[:6]+=dx;q[6:]+=np.array([-cdelta,cdelta])+sign*eps/2
                assert np.all(q>=np.asarray(domain['lower'])) and np.all(q<=np.asarray(domain['upper']))
                for vlabel,v in [('rest',np.zeros(8)),('common_slide',np.r_[np.zeros(6),-.0001,-.0001]),('differential_slide',np.r_[np.zeros(6),-.0001,.0001])]:
                    rows.append(dict(arm_profile=label,opening_shift_m=cdelta,input_residual_m=sign*eps,velocity_profile=vlabel,**probe(q,v)))
csvwrite(OUT/'static_joint_and_slider_witnesses.csv',rows)
same=[r for r in rows if r['input_residual_m']==.0025 and r['velocity_profile']=='rest']
small=min(same,key=lambda r:r['k_N_per_m']);large=max(same,key=lambda r:r['k_N_per_m'])
assert large['k_N_per_m']-small['k_N_per_m']>.001
warm=[dict(label='scratch_fixed_q_r_zero_actual_buffer',**probe(reference,np.zeros(8),w)) for w in [-100.,0.,100.]]
csvwrite(OUT/'warmstart_static_checks.csv',warm)
assert float(data.time)==0.0 and np.all(data.ctrl==0)
summary=dict(scope='exact scalar equality algebra and real normalized frozen mechanical parameters on the 8D region. Binary solver residual is kept separate.',
    domain_sha256=sha(closed('local_safe_domain/local_safe_domain_certificate.json')),model_sha256=sha(xml),scene_sha256=geom['scene_sha256'],
    path_sha256=sha(closed('bench_trajectory/bench_path.npz')),source_state_sha256=read(closed('admission/start_87z9c4y_/local_start.json'))['source_state_hash'],
    metadata='Initial planned state e=0, v=0, ctrl=r. Physical installed identity belongs to P0.',
    inverse_effective_mass_per_kg=[lower(Alo),upper(Ahi)],compiled_diagApprox_per_kg=float(w0),R_per_kg=[lower(Rlo),upper(Rhi)],
    K_per_s2=upper(K),B_per_s=upper(B),k_position_N_m=[lower(klow),upper(khigh)],b_Ns_m=[lower(blo),upper(bhigh)],
    max_abs_e_m=upper(maxe),S_position_upper_J=upper(khigh*maxe**2/2),S_at_origin_J=0.,
    energy_quadratic_coefficient_J_per_m2=[lower(klow/2),upper(khigh/2)],
    parameterization='y=(six arm angles,c=(qR-qL)/2), e=qL+qR, S(y,e)=integral_0^e K I(s) s/(A(y,s)+R(s)) ds',
    uniform_mass_sensitivity=dict(coordinates='numerical SI rad=1 and m=1; norms with unit-coordinate scaling',
      max_ancestor_to_COM_lever_m=upper(max(reach(b) for b in bodylist)),M_inverse_norm_upper=upper(minv),
      partial_M_norm_rotation_upper=upper(dMrot),partial_M_norm_slide_upper=upper(dMslide),
      abs_dA_dq_upper=[upper(x) for x in gradA],abs_dS_dy_upper=[upper(x) for x in gradS]),
    residual_only_class_fails=dict(residual_m=.0025,points=[small,large],k_spread_N_m=large['k_N_per_m']-small['k_N_per_m']),
    native_zero_actuator_scalar_max_abs_difference_N=max(abs(r['native_algebra_residual_N']) for r in rows+warm),
    finite_static_cases=len(rows),distinct_static_q=len(rows)//3,extra_warmstart_diagnostics=3,
    deterministic_checks_scope='numerical diagnostics, separate from full-domain analytic bound',
    equality_solver_iterations=int(model.opt.iterations),native_tolerance=float(model.opt.tolerance),soft_rows=int(data.nefc),
    native_actual_whole_domain_defect_proved=False,integration_calls=0,control_dispatches=0,
    sources={f'src/engine/{p}':sha(ROOT/'native_discrete_model/upstream_3.2.3/src/engine'/p) for p in ['engine_core_constraint.c','engine_forward.c','engine_solver.c']})
dump(OUT/'whole_domain_storage.json',summary)
summary_rows=[]
for e_mm in (0,.2,.6,1.,2.5,4.,8.,16.):
    e=F(str(e_mm))/1000
    summary_rows.append(dict(abs_residual_mm=e_mm,lower_mJ=lower(klow*e**2*500) if e else 0.,upper_mJ=upper(khigh*e**2*500) if e else 0.))
csvwrite(OUT/'whole_domain_storage_bands.csv',summary_rows)
print(json.dumps({k:summary[k] for k in ('inverse_effective_mass_per_kg','k_position_N_m','S_position_upper_J','finite_static_cases','native_zero_actuator_scalar_max_abs_difference_N')}))
