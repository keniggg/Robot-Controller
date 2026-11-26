"""Enclose the frozen implicitfast linear solve at the exact singleton.
It consumes archived forward coefficients. No world state is advanced or rendered."""
import csv, ctypes, hashlib, json, math, os, sys
from pathlib import Path
from fractions import Fraction
OUT=Path(__file__).resolve().parent
ROOT=OUT.parent
PARENT=ROOT.parent/'SIM-VT-ROBUST-06A_20261124T040129Z_2b6c20'
P0=ROOT/'initial_state_identity/readback'
LOCK=ROOT.parent/'SIM-VT-ROBUST-03A_20261123T061459Z_9b7d04/restore_design/locked_inputs.json'
SRC=ROOT/'native_discrete_model/upstream_3.2.3/src/engine'
def load(p):return json.loads(p.read_bytes())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def dump(name,x):(OUT/name).write_text(json.dumps(x,indent=2,allow_nan=False)+'\n')
def csvout(name,rows):
    with (OUT/name).open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=rows[0]);writer.writeheader();writer.writerows(rows)

# Exact rational endpoint arithmetic followed by directed binary64 conversion.
# Covers independent rounding and fused multiply/add with no empirical epsilon.
def round_toward(x,up):
    z=float(x)
    assert math.isfinite(z)
    if (up and Fraction(z)<x) or (not up and Fraction(z)>x):
        import numpy as np
        z=float(np.nextafter(z,math.inf if up else -math.inf))
    return z
def pt(x):return (float(x),float(x))
def add(a,b):
    return (round_toward(Fraction(a[0])+Fraction(b[0]),False),
            round_toward(Fraction(a[1])+Fraction(b[1]),True))
def neg(a):return -a[1],-a[0]
def mul(a,b):
    xs=[Fraction(x)*Fraction(y) for x in a for y in b]
    return round_toward(min(xs),False),round_toward(max(xs),True)
def div(a,b):
    assert b[0]*b[1]>0
    xs=[Fraction(x)/Fraction(y) for x in a for y in b]
    return round_toward(min(xs),False),round_toward(max(xs),True)
def madd(a,b,c):return add(a,mul(b,c))
def factor_solve(qmat,rhs,adr,parent):
    ld=qmat.copy(); pivots=[]
    for k in reversed(range(8)):
        p=adr[k];pivots.append(dict(axis=k,interval=ld[p]))
        assert ld[p][0]>1e-15
        i=parent[k];x=p+1
        while i>=0:
            scale=div(ld[x],ld[p])
            cnt=adr[i+1]-adr[i] # all ancestors of a child are < 7
            for n in range(cnt):
                ld[adr[i]+n]=madd(ld[adr[i]+n],neg(scale),ld[x+n])
            ld[x]=scale
            i=parent[i];x+=1
    di=[div(pt(1.),ld[p]) for p in adr]
    a=rhs.copy()
    for i in reversed(range(8)):
        j=parent[i];p=adr[i]+1
        while j>=0:
            a[j]=madd(a[j],neg(ld[p]),a[i]);j=parent[j];p+=1
    a=[mul(x,y) for x,y in zip(a,di)]
    for i in range(8):
        j=parent[i];p=adr[i]+1
        while j>=0:
            a[i]=madd(a[i],neg(ld[p]),a[j]);j=parent[j];p+=1
    return a,pivots

def main():
    actual=load(P0/'derived_on_scratch.json')
    source=load(P0/'bound_bench_108.json')
    cert=load(PARENT/'local_safe_domain/local_safe_domain_certificate.json')
    path=PARENT/'bench_trajectory/bench_path.npz'
    lock=load(LOCK)['inputs']
    for k in ('runtime_configuration','runtime___init__.py','runtime_libmujoco.so.3.2.3','runtime__functions.cpython-38-x86_64-linux-gnu.so'):
        assert sha(Path(lock[k]['path']))==lock[k]['sha256']
    cfg=load(Path(lock['runtime_configuration']['path']))
    sys.path[:0]=[cfg['mujoco_path'],cfg['python_user_site'],'/usr/lib/python3/dist-packages']
    import numpy as np
    os.environ['MUJOCO_GL']='disable'
    import mujoco as mj
    assert mj.__version__=='3.2.3'
    xml=PARENT/'audit/frozen_parent/models/stop_bench/model.xml'
    assert actual['model_sha256']==cert['model_sha256']==sha(xml)
    assert actual['source_state_sha256']==source['frozen_state_sha256']
    m=mj.MjModel.from_xml_path(str(xml)); d=mj.MjData(m)
    h=float(m.opt.timestep)
    assert h==.002 and int(m.opt.integrator)==int(mj.mjtIntegrator.mjINT_IMPLICITFAST)
    assert list(m.jnt_type)==[3]*6+[2]*2 and m.na==0 and m.nplugin==0 and m.nflex==0 and m.ntendon==0
    assert (m.dof_damping==0).all() and m.opt.viscosity==m.opt.density==0 and (m.dof_simplenum==0).all() and m.opt.disableflags==0
    assert (m.actuator_gaintype==0).all() and (m.actuator_biastype==1).all() and (m.actuator_dyntype==0).all()
    assert list(m.actuator_trnid[:,0])==list(range(8)) and (m.actuator_gear[:,0]==1).all() and not np.any(m.actuator_gear[:,1:])
    assert (m.actuator_trntype==int(mj.mjtTrn.mjTRN_JOINT)).all()
    assert actual['ncon']==0 and actual['nefc']==1 and actual['eq_active']==[True]
    assert actual['qacc_warmstart']==actual['qacc'] and all(k==0. for k in actual['pre_forward_qacc_warmstart'])
    assert sha(path)==actual['path_sha256']
    with np.load(path,allow_pickle=False) as ar:
        qr=ar['ref']
        assert np.array_equal(qr[0],qr[1]) and np.array_equal(qr[0],actual['ctrl'])
    adr=list(map(int,m.dof_Madr));pid=list(map(int,m.dof_parentid));kv=-m.actuator_biasprm[:,2]
    assert m.nM==len(actual['qM']) and len(adr)==8 and len(qr)==247
    inp=[pt(z) for z in actual['qM']]
    deriv=np.zeros(m.nM);deriv[adr]=-kv
    mh=[madd(z,pt(-h),pt(v)) for z,v in zip(inp,deriv)]
    rhs=[add(pt(x),pt(y)) for x,y in zip(actual['qfrc_smooth'],actual['qfrc_constraint'])]
    a,pivots=factor_solve(mh,rhs,adr,pid)
    # Independent native factorization/solve of detached arrays; original qpos, qvel and time untouched.
    so=ctypes.CDLL(lock['runtime_libmujoco.so.3.2.3']['path'])
    ptr=ctypes.c_void_p
    E=ctypes.c_int
    def call(name,types,args):
        fn=getattr(so,name);fn.argtypes=types;fn.restype=None
        fn(*args)
    def p(arr):return arr.ctypes.data_as(ptr)
    mass=np.ascontiguousarray(actual['qM'],dtype=np.float64); low=np.empty_like(mass); inv=np.zeros(8)
    smooth=np.array(actual['qfrc_smooth']);con=np.array(actual['qfrc_constraint']);nomrhs=np.empty(8);nommat=np.empty_like(mass)
    mj.mju_addScl(nommat,mass,deriv,-h)
    mj.mju_add(nomrhs,smooth,con)
    call('mj_factorI',[ptr,ptr,ptr,ptr,ptr,ptr],[m._address,d._address,p(nommat),p(low),p(inv),None])
    call('mj_solveLD',[ptr,ptr,E,ptr,ptr],[m._address,p(nomrhs),1,p(low),p(inv)])
    assert all(l<=c<=u for (l,u),c in zip(a,nomrhs))
    q0=actual['qpos'];v0=actual['qvel']
    v1=[madd(pt(v),pt(h),ac) for v,ac in zip(v0,a)]
    q1=[madd(pt(q),pt(h),v) for q,v in zip(q0,v1)]
    assert all(low<=x<=y<=hi for (low,hi),(x,y) in zip(cert['actual_q8_bounds'],q1))
    cols=[]
    for i,(ac,v,q) in enumerate(zip(a,v1,q1)):
        cols.append(dict(axis=cert['axes'][i],q0=q0[i],v0=v0[i],constrained_forward_qacc=actual['qacc'][i],
            implicit_acc_lower=ac[0],implicit_acc_upper=ac[1],native_detached_LD_solve=nomrhs[i],
            velocity_lower=v[0],velocity_upper=v[1],position_lower=q[0],position_upper=q[1],
            max_delta_from_center=max(abs(z-q0[i]) for z in q),unit='rad' if i<6 else 'm'))
    csvout('first_boundary_axes.csv',cols)
    assert d.time==0 and np.array_equal(d.qpos,m.qpos0) and not np.any(d.qvel) and not np.any(d.ctrl)
    files=[path,xml,P0/'derived_on_scratch.json',P0/'bound_bench_108.json',PARENT/'local_safe_domain/local_safe_domain_certificate.json',
           PARENT/'controller_integration/boundary.py',SRC/'engine_forward.c',SRC/'engine_core_smooth.c',SRC/'engine_derivative.c',SRC/'engine_support.c',
           ROOT.parent/'SIM-VT-ROBUST-03A_20261123T061459Z_9b7d04/api_audit/upstream_3.2.3/src/engine/engine_util_blas.c']
    index=dict(native_model_version=mj.__version__,initial=actual['source_state_sha256'],path_sha256=sha(path),
        local_reference_trajectory_rows=247,position_domain_only=True,
        prefix_scope='common starting boundary for every allowed future STOP and one possible in-flight row; r[0]==r[1]',
        certified_native_edges_from_exact_start=1,covered_physical_times_s=[0.0,.002],native_steps_executed=0,
        native_control_dispatches=0,extra_forward_calls=0,cold_mjdata_state_changed=False,
        new_operations='model metadata and detached native matrix factorization/solve only; original state never advanced',
        solve='interval enclosure of the binary64 sparse LDL program plus independent frozen-library solve on detached arrays',
        state_first_boundary=dict(q=q1,v=v1,ctrl=actual['ctrl'],warmstart=actual['qacc_warmstart'],eq_active=actual['eq_active'],
            time_s=h,activation=[],other_input_fields='unchanged at frozen zero initial inputs',inflight_reference_count=[0,1],
            latch_mode=['running','stop_pending','frozen']),
        state_step0=dict(q=q0,v=v0,ctrl=actual['ctrl'],warmstart=actual['pre_forward_qacc_warmstart'],eq_active=actual['eq_active']),
        pivot_intervals=pivots,force_velocity_derivative_diagonal=(-kv).tolist(),dof_matrix_addresses=adr,parent_dofs=pid,
        max_hinge_delta_rad=max(r['max_delta_from_center'] for r in cols[:6]),max_slider_delta_m=max(r['max_delta_from_center'] for r in cols[6:]),
        local_clearance_bound_m=cert['minimum_clearance_conservative_m'],source_sha256={str(p):sha(p) for p in files},
        native_terminal_clearance=None,native_certified_terminal_timestep=None)
    dump('first_boundary.json',index)
    print(index['max_hinge_delta_rad'],index['max_slider_delta_m'],','.join('%.9g'%z for z in nomrhs))
if __name__=='__main__':main()
