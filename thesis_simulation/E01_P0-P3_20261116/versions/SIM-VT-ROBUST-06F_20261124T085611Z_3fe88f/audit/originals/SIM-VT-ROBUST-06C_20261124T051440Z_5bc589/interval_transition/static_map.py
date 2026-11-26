"""Query a single conditional discrete graph at a static input. Never run an integrator.
The compiled binary supplies frozen forward coefficients and detached linear algebra.
Only scalar Python numbers form candidate boundary expressions, by exact nearest-even rounding.
"""
import os, sys, csv, json, ctypes, hashlib, subprocess
from fractions import Fraction
from pathlib import Path
O=Path(__file__).resolve().parent
ROOT=O.parent
BASE=ROOT.parent
B=BASE/'SIM-VT-ROBUST-06B_20261124T045009Z_1f3921'
A=BASE/'SIM-VT-ROBUST-06A_20261124T040129Z_2b6c20'
P=BASE/'SIM-VT-ROBUST-06-PREP_20261124T033231Z_7b6315'
LOCK=BASE/'SIM-VT-ROBUST-03A_20261123T061459Z_9b7d04/restore_design/locked_inputs.json'
def read(p): return json.loads(p.read_bytes())
def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest()
def write(path,x):
    with path.open('x',encoding='utf-8') as f: json.dump(x,f,ensure_ascii=False,indent=2,allow_nan=False)
def csvout(p,rows):
    with p.open('x',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
inputs=read(LOCK)['inputs']
for key in ['runtime_configuration','runtime_libmujoco.so.3.2.3','runtime___init__.py','runtime__functions.cpython-38-x86_64-linux-gnu.so']:
    assert sha(Path(inputs[key]['path']))==inputs[key]['sha256']
cfg=read(Path(inputs['runtime_configuration']['path']))
sys.path[:0]=[cfg['mujoco_path'],cfg['python_user_site'],'/usr/lib/python3/dist-packages']
os.environ['MUJOCO_GL']='disable'
import numpy as np
import mujoco as mj
from math import isfinite
so=ctypes.CDLL(inputs['runtime_libmujoco.so.3.2.3']['path'])
assert mj.__version__=='3.2.3' and so.mjp_pluginCount()==0
def bits(x):return np.array(x,dtype='<f8').tobytes()
def vhash(x):return hashlib.sha256(bits(x)).hexdigest()
def array(q):return np.asarray(q,dtype=np.float64)
def li(q):return np.asarray(q).tolist()
def ptr(q):return q.ctypes.data_as(ctypes.c_void_p)
PVOID=ctypes.c_void_p
def setup(name,types):
    fun=getattr(so,name);fun.argtypes=types;fun.restype=None;return fun
factor=setup('mj_factorI',[PVOID]*6)
solve=setup('mj_solveLD',[PVOID,PVOID,ctypes.c_int,PVOID,PVOID])
derivative=setup('mjd_smooth_vel',[PVOID,PVOID,ctypes.c_int])
# Source files in 06B are already paired to the upstream 3.2.3 revision.
src=B/'native_discrete_model/upstream_3.2.3/src/engine'
xml=P/'models/stop_bench/model.xml'
old=read(B/'initial_state_identity/readback/bound_bench_108.json')
assert sha(xml)==old['model_sha256']
m=mj.MjModel.from_xml_path(str(xml));h=float(m.opt.timestep)
assert m.nv==m.nu==m.nq==8 and list(m.jnt_type)==[3]*6+[2]*2 and m.nplugin==m.nsensor==m.na==0
assert m.opt.disableflags==m.opt.enableflags==0 and int(m.opt.integrator)==int(mj.mjtIntegrator.mjINT_IMPLICITFAST)
assert not m.nflex and not m.ntendon and not m.nmocap and not m.opt.density and not m.opt.viscosity
assert h==.002 and np.array_equal(m.jnt_qposadr,np.arange(8)) and np.array_equal(m.jnt_dofadr,np.arange(8))
assert all(getattr(mj,'get_mjcb_'+n)() is None and PVOID.in_dll(so,'mjcb_'+n).value is None for n in ['control','passive','act_dyn','act_gain','act_bias','sensor','contactfilter','time'])
assert ctypes.CDLL(None).fegetround()==0
# No native advance entry point is accessible in this study's scripts.
def disabled(*args,**kw):raise RuntimeError('native step/integration/dispatch unavailable')
for attr in ('mj_step','mj_step1','mj_step2','mj_implicit','mj_implicitSkip','mj_Euler','mj_EulerSkip','mj_RungeKutta','mj_integratePos','mjd_transitionFD','mj_forwardSkip'):
    if hasattr(mj,attr):setattr(mj,attr,disabled)
spec=8191
M_SOURCE=B/'initial_state_identity/readback/full_states.npz'
with np.load(M_SOURCE,allow_pickle=False) as archive: seed=archive['bench_source']
coef_calls=0
def plus_prod(x,h,y):
    # Separate correctly rounded binary64 mul and add in the actual x86 binary.
    prod=float(Fraction(float(h))*Fraction(float(y)))
    return float(Fraction(float(x))+Fraction(prod))

def evaluate(q,v,warm,ref,source_time,details=False):
    global coef_calls
    d=mj.MjData(m)
    u=seed.copy()
    u[0]=source_time;u[1:9]=q;u[9:17]=v;u[17:25]=warm;u[25:33]=ref
    assert np.all(np.isfinite(u)) and not np.any(np.abs(u)>1e6)
    mj.mj_setState(m,d,u,spec)
    zero=d.time
    mj.mj_forward(m,d);coef_calls+=1
    assert d.time==zero and np.array_equal(d.qpos,q) and np.array_equal(d.qvel,v) and np.array_equal(d.ctrl,ref)
    assert d.ncon==0 and d.nefc==1 and d.eq_active[0] and not any(int(i.number) for i in d.warning)
    assert not np.any(~np.isfinite(d.qacc)) and np.max(abs(d.qacc))<1e8 and np.array_equal(d.qacc,d.qacc_warmstart)
    # Even for nearby perturbed postures, ask the actual binary for M, Newton output, and D.
    derivative(m._address,d._address,0)
    der=np.ascontiguousarray(d.qDeriv[d.mapD2M]); mh=np.empty(m.nM)
    mj.mju_addScl(mh,d.qM,der,-h)
    rhs=np.empty(8);mj.mju_add(rhs,d.qfrc_smooth,d.qfrc_constraint)
    acc=rhs.copy();ld=np.empty_like(mh);iv=np.empty(8)
    factor(m._address,d._address,ptr(mh),ptr(ld),ptr(iv),None)
    solve(m._address,ptr(acc),1,ptr(ld),ptr(iv))
    # Only directed arithmetic on detached arrays; store the exact reachable singleton separately.
    vv=np.array([plus_prod(x,h,y) for x,y in zip(v,acc)])
    qq=np.array([plus_prod(x,h,y) for x,y in zip(q,vv)])
    cross=v.copy()
    mj.mju_addToScl(cross,acc,h)
    assert bits(cross)==bits(vv)
    out=np.r_[qq,vv,d.qacc_warmstart]
    if details=='graph':
        return out, (d.qM.copy(), der.copy(), d.qfrc_smooth.copy(), d.qfrc_constraint.copy(), acc, d.qacc.copy(), int(sum(d.solver_niter)))
    if not details:return out
    # Independent inherited interval implementation on the packed sparse LDL graph.
    sys.path.insert(0,str(B/'interval_transition'))
    import first_boundary as fb
    mass=[fb.madd(fb.pt(float(mi)),fb.pt(-h),fb.pt(float(di))) for mi,di in zip(d.qM,der)]
    force=[fb.add(fb.pt(float(x)),fb.pt(float(y))) for x,y in zip(d.qfrc_smooth,d.qfrc_constraint)]
    abi,piv=fb.factor_solve(mass,force,list(map(int,m.dof_Madr)),list(map(int,m.dof_parentid)))
    ve=[fb.madd(fb.pt(float(vi)),fb.pt(h),ai) for vi,ai in zip(v,abi)]
    qe=[fb.madd(fb.pt(float(qi)),fb.pt(h),vi) for qi,vi in zip(q,ve)]
    for vec,encl in ((acc,abi),(vv,ve),(qq,qe)):
        assert all(lo<=el<=hi for el,(lo,hi) in zip(vec,encl))
    den=np.empty((8,8));mj.mj_fullM(m,den,mh)
    return out,dict(q0=li(q),v0=li(v),warmstart0=li(warm),q1=li(qq),v1=li(vv),warmstart1=li(d.qacc_warmstart),
        q1_enclosure=qe,v1_enclosure=ve,reference=li(ref),current_time=source_time,static_input_108_sha256=vhash(u),
        M_packed=li(d.qM),D_packed=li(der),M_minus_hD=li(mh),implicit_acc=li(acc),implicit_acc_interval=abi,
        qfrc_bias=li(d.qfrc_bias),qfrc_actuator=li(d.qfrc_actuator),qfrc_passive=li(d.qfrc_passive),qfrc_constraint=li(d.qfrc_constraint),
        qfrc_smooth=li(d.qfrc_smooth),rhs=li(rhs),LD=li(ld),inverse_diagonals=li(iv),
        qacc_native=li(d.qacc),lambda_native=li(d.efc_force),eq_impedance_R=li(d.efc_R),
        solver_niter=li(d.solver_niter),ncon=d.ncon,nefc=d.nefc,ne=d.ne,
        max_linear_residual_float=float(np.linalg.norm(den@acc-rhs,np.inf)),
        mass_implicit_eigenvalue_range=li(np.linalg.eigvalsh(den)[[0,-1]]),binary64_domain='single exact model, binary, source vector, and reference at each graph leaf',
        native_step_calls=0,forward_delta_time=d.time-zero)
