"""Enumerate the reference-index and STOP-prefix finite graph over one fixed comparison horizon.
Each node is a proof object: evaluate its static coefficients at one exact joint state, copy
the concrete result of the detached frozen packed solve, and compute rational RN-even images.
No sampler, integrator, controller, time-advance or hardware API is called.
"""
import time,sys,os,math
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
sys.path.insert(0,str(Path(__file__).resolve().parent))
import static_map as sm
from static_map import np,ROOT,O,read,write,csvout,li
from boundary_graph import inputs
identity,s,r,path=inputs('new')
domain=read(ROOT/'geometry_binding/local_safe_domain.json')
assert read(ROOT/'geometry_binding/geometry_proof.json')['status']=='PASS'
lo=np.array(domain['lower']);hi=np.array(domain['upper'])
horizon=len(r)-1
NUM=3
clock=[0.]
for k in range(2*horizon):clock.append(clock[-1]+sm.h)
states0=np.r_[s[1:9],s[9:17],s[17:25]]
def graph(init, refs, start):
    n=len(refs)
    allx=np.empty((n+1,24));allx[0]=init
    coeff=np.empty((n,2*sm.m.nM+33))
    for t,row in enumerate(refs):
        x=allx[t]
        o,(mass,der,smooth,con,acc,w,nit)=sm.evaluate(x[:8],x[8:16],x[16:],r[row],clock[start+t],details='graph')
        assert np.all(o[:8]>=lo) and np.all(o[:8]<=hi)
        assert np.all(o[:8]>=sm.m.jnt_range[:,0]) and np.all(o[:8]<=sm.m.jnt_range[:,1])
        assert np.array_equal(w,o[16:])
        allx[t+1]=o
        coeff[t]=np.r_[mass,der,smooth,con,acc,w,nit]
    return allx,coeff

# All interval endpoints use outward nextafter, including signs and reversal of signed products.
def add(a,b):
    return np.nextafter(a[0]+b[0],-np.inf),np.nextafter(a[1]+b[1],np.inf)
def neg(a):return -a[1],-a[0]
def prod(a,b):
    vals=[a[0]*b[0],a[1]*b[0],a[0]*b[1],a[1]*b[1]]
    return np.nextafter(np.minimum.reduce(vals),-np.inf),np.nextafter(np.maximum.reduce(vals),np.inf)
def quo(a,b):
    assert np.all(b[0]>0)
    return prod(a,(np.nextafter(1/b[1],-np.inf),np.nextafter(1/b[0],np.inf)))
def interval_check(x,co):
    # Evaluate the underlying packed sparse program on all edges, vectorized across
    # independent nodes. No common axis box is formed from different states.
    m=sm.m.nM;adr=list(map(int,sm.m.dof_Madr));parent=list(map(int,sm.m.dof_parentid))
    def pt(x):return (x,x)
    ld=[add(pt(co[:,i]),prod(pt(-sm.h),pt(co[:,m+i]))) for i in range(m)]
    a=[add(pt(co[:,2*m+i]),pt(co[:,2*m+8+i])) for i in range(8)]
    for k in reversed(range(8)):
        i=parent[k];t=adr[k]+1;assert np.all(ld[adr[k]][0]>1e-15)
        while i>=0:
            sc=quo(ld[t],ld[adr[k]])
            for n in range(adr[i+1]-adr[i]):
                ld[adr[i]+n]=add(ld[adr[i]+n],prod(neg(sc),ld[t+n]))
            ld[t]=sc;i=parent[i];t+=1
    for i in reversed(range(8)):
        j=parent[i];k=adr[i]+1
        while j>=0:
            a[j]=add(a[j],prod(neg(ld[k]),a[i]));j=parent[j];k+=1
    a=[prod(k,quo(pt(1.),ld[j])) for k,j in zip(a,adr)]
    for i in range(8):
        j=parent[i];k=adr[i]+1
        while j>=0:
            a[i]=add(a[i],prod(neg(ld[k]),a[j]));j=parent[j];k+=1
    extent=np.empty((len(co),8,4))
    for j in range(8):
        ac=co[:,2*m+16+j];assert np.all(a[j][0]<=ac) and np.all(ac<=a[j][1])
        v=add(pt(x[:-1,8+j]),prod(pt(sm.h),a[j]));q=add(pt(x[:-1,j]),prod(pt(sm.h),v))
        assert np.all((v[0]<=x[1:,8+j])&(x[1:,8+j]<=v[1])&(q[0]<=x[1:,j])&(x[1:,j]<=q[1]))
        assert np.all((q[0]>=lo[j])&(q[1]<=hi[j]))
        extent[:,j,0]=q[0];extent[:,j,1]=q[1];extent[:,j,2]=v[0];extent[:,j,3]=v[1]
    return extent

def cycle(x):
    seen={}
    for i,row in enumerate(x):
        key=sm.bits(row)
        if key in seen:return seen[key],i
        seen[key]=i
    return None

def evaluate_prefix(args):
    idx,x=args
    ys,co=graph(x,[idx]*horizon,idx)
    ext=interval_check(ys,co)
    return idx,ys,co,ext,cycle(ys)

def main():
    start=time.monotonic();normal,normal_coeff=graph(states0,range(horizon),0)
    nx=interval_check(normal,normal_coeff)
    # The native loop holds the latest accepted immutable row. Only the last row matters
    # to subsequent dynamics; source logical timings remain distinct in the prefix table.
    freeze=np.empty((len(r),horizon+1,24)); coeff=np.empty((len(r),horizon,normal_coeff.shape[1]))
    ext=np.empty((len(r),horizon,8,4))
    rows=[]
    with ProcessPoolExecutor(max_workers=NUM) as pool:
        for idx,ys,co,e,cyc in pool.map(evaluate_prefix,enumerate(normal),chunksize=3):
            freeze[idx]=ys;coeff[idx]=co;ext[idx]=e
            rows.append(dict(last_reference_index=idx,initial_boundary=idx,examined_edges=horizon,absolute_last_boundary=idx+horizon,
                 min_axis_room_rad=float(min((e[:,:6,0]-lo[:6]).min(),(hi[:6]-e[:,:6,1]).min())),
                 min_slider_room_m=float(min((e[:,6:,0]-lo[6:]).min(),(hi[6:]-e[:,6:,1]).min())),
                 last_max_hinge_speed_rad_s=float(np.max(np.abs(ys[-1,8:14]))),last_max_slider_speed_m_s=float(np.max(np.abs(ys[-1,14:16]))),
                 repeated_state_first=None if cyc is None else cyc[0],repeated_state_second=None if cyc is None else cyc[1],
                 all_settled=None,physical_hold_end=None))
    np.savez_compressed(O/'finite_states.npz',normal=normal,frozen=freeze,references=r,simtime=np.array(clock))
    np.savez_compressed(O/'finite_coefficients.npz',normal=normal_coeff,frozen=coeff)
    np.savez_compressed(O/'finite_enclosures.npz',normal=nx,frozen=ext)
    csvout(O/'finite_freeze_windows.csv',rows)
    prefix=[]
    for k in range(len(r)):
        for delta in range(2 if k<horizon else 1):
            j=k+delta
            prefix.append(dict(request_after_row=k,inflight=delta,final_accepted_row=j,normal_edges=j,freeze_math_edges=horizon,
                    last_covered_sim_step=j+horizon,terminal_hold_verified=False,physical_time_bound=None,wall_time_bound=None))
    csvout(O/'finite_timing_rows.csv',prefix)
    assert len(prefix)==493
    write(O/'finite_coverage.json',dict(status='PASS_FINITE_MATHEMATICAL_GRAPH_ONLY',new_source_state_sha256=sm.vhash(s),
        model_sha256=sm.sha(sm.xml),path_sha256=sm.sha(path),scene_sha256=identity['scene_sha256'],
        geometry_certificate_sha256=sm.sha(ROOT/'geometry_binding/geometry_proof.json'),local_domain_sha256=sm.sha(ROOT/'geometry_binding/local_safe_domain.json'),
        kernel_sha256=sm.sha(O/'static_map.py'),native_abi_sha256=sm.inputs['runtime_libmujoco.so.3.2.3']['sha256'],
        normal_edges=horizon,freeze_starts=len(r),logical_stop_cases=len(prefix),freeze_edges_per_start=horizon,total_freeze_edges=len(r)*horizon,
        ordinal_time='for last accepted index j, x_j precedes use of r_j; frozen[j,t] is the graph at j+t; time rounded by repeated scalar binary64 addition, independent of camera or I/O',
        finite_window_seconds=sm.h*horizon,finite_window_origin='same number of mathematical intervals as the original track; comparison horizon only',
        state_order='q8 then v8 then warmstart8; eq_active=1; original constant external and plugin fields; held reference is explicit in each row',
        coefficient_column_order=['packed_M_35','mapped_D_35','qfrc_smooth_8','qfrc_constraint_8','implicit_acc_8','next_warmstart_8','sum_newton_iterations_1'],
        interval_columns=['q_lo','q_hi','v_lo','v_hi'],float_domain='fixed binary64 singleton state and distinct reference-logic branches; actual Newton work including warmstart evaluated on each static case; no perturbation-set claims',
        min_axis_room_rad=min(row['min_axis_room_rad'] for row in rows),min_slider_room_m=min(row['min_slider_room_m'] for row in rows),
        count_repeated_states=sum(row['repeated_state_first'] is not None for row in rows),end_max_hinge_speed_rad_s=max(row['last_max_hinge_speed_rad_s'] for row in rows),
        end_max_slider_speed_m_s=max(row['last_max_slider_speed_m_s'] for row in rows),end_states_with_verified_all_settled=0,
        enclosing_deterministic_edges=horizon+len(r)*horizon,coefficient_mj_forward_calls=horizon+len(r)*horizon,math_workers=NUM,wall_duration_compute_s=time.monotonic()-start,
        physical_steps=0,control_dispatches=0,hold_end_qualified=False,unbounded_horizon_stop_coverage='UNPROVEN',
        force_static_solver_data_hash=sm.sha(O/'finite_coefficients.npz'),state_hash=sm.sha(O/'finite_states.npz'),interval_hash=sm.sha(O/'finite_enclosures.npz')))
    print('Finite graph covered',horizon+len(r)*horizon,'edges; successful physics/stops 0',time.monotonic()-start,flush=True)
if __name__=='__main__':main()
