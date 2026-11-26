"""Outer box recurrence after the common native edge; explicitly qualify finite-precision solver coverage.
Only arithmetic on measured coefficients and mechanical constants is performed."""
import csv, hashlib, json, math
from fractions import Fraction as F
from pathlib import Path
import numpy as np
from first_boundary import ROOT,OUT,PARENT,load,pt,add,neg,mul,madd,round_toward,csvout,dump,sha

def Q(x):return F(float(x))
def rootup(x):
    assert x>=0
    y=math.sqrt(float(x))
    while F(y)**2<x: y=float(np.nextafter(y,math.inf))
    return F(y)
def absmax(pair):return max(abs(Q(x)) for x in pair)
def l1(v):return sum(abs(Q(x)) for x in v)
def print_up(x):return round_toward(x,True)

def main():
    first=load(OUT/'first_boundary.json')
    orig=load(PARENT/'reachable_sets/zero_step_dynamics.json')
    soft=load(ROOT/'soft_constraint_energy/whole_domain_storage.json')
    local=load(PARENT/'local_safe_domain/local_safe_domain_certificate.json')
    assert first['initial']==soft['source_state_sha256']
    box=local['actual_q8_bounds']; names=local['axes']
    params={b['name']:b for b in orig['body_inertial_parameters']}
    bodies=[params['Link'+str(i+1)] for i in range(8)]
    # The only articulated bodies on this scene are the eight moving links.
    parents=[-1,0,1,2,3,4,5,5]
    assert all(b['parent']==('world' if i<0 else bodies[i]['name']) for b,i in zip(bodies,parents))
    masses=[Q(b['mass_kg']) for b in bodies]
    inertia=[max(Q(x) for x in b['inertia_principal_kg_m2']) for b in bodies]
    imin=[min(Q(x) for x in b['inertia_principal_kg_m2']) for b in bodies]
    com=[l1(b['inertial_offset']) for b in bodies]
    offsets=[l1(b['body_offset'])+(absmax(box[i]) if i>=6 else 0) for i,b in enumerate(bodies)]
    ancestors=[];levers=[]
    for b in range(8):
        chain={};i=b;length=com[b]
        while i>=0:
            chain[i]=length
            length+=offsets[i]
            i=parents[i]
        ancestors.append(chain.keys());levers.append(chain)
    # |qdot_j|/sqrt(2 kinetic energy) bounds the dual norm of generalized force e_j.
    dual=[]
    for j,p in enumerate(parents):
        if j<6:
            dual.append(rootup(1/imin[j]+(1/imin[p] if p>=0 else 0)))
        else:
            arm=p;L=com[j]+offsets[j]+com[arm]
            dual.append(rootup(1/masses[j]+1/masses[arm]+L**2/imin[arm]))
    r0=first['state_step0']['q'];initial=first['state_first_boundary']
    q=initial['q'];v=initial['v']
    qref=np.load(PARENT/'bench_trajectory/bench_path.npz',allow_pickle=False)['ref']
    h=Q(orig['timestep_s']);kp=list(map(Q,orig['kp']));kd=list(map(Q,orig['kv']))
    g=l1(orig['gravity']);Mtot=sum(masses)
    kdmin=min(kd); norm_g_dual=g*rootup(Mtot)
    # One-equality minimum with rigorous mechanical inverse-mass bounds, strictly positive R.
    amin=Q(soft['inverse_effective_mass_per_kg'][0]); Kmax=Q(soft['K_per_s2']);Bmax=Q(soft['B_per_s'])
    assert amin>0 and soft['R_per_kg'][0]>0
    forcecap=[absmax(r) for r in orig['force_range']]
    rows=[];stages=[];lower=0
    for k in range(1,247):
        # Union of all prefix freezes and one in-flight reference. For this indexed interval,
        # even an in-flight row cannot be beyond row k. Leaving earlier frozen remains allowed.
        refs=[(float(min(qref[:k+1,j])),float(max(qref[:k+1,j]))) for j in range(8)]
        tau=[];V=list(map(absmax,v));gparts=[];cor=[]
        for j in range(8):
            raw=add(mul(pt(float(kp[j])),add(refs[j],neg(q[j]))),mul(pt(-float(kd[j])),v[j]))
            tau.append(min(forcecap[j],absmax(raw)))
        w=[];alpha=[];a_o=[];Fi=[];Ni=[]
        for j,p in enumerate(parents):
            wp=w[p] if p>=0 else F(0);ap=alpha[p] if p>=0 else F(0)
            ao=(a_o[p] if p>=0 else F(0))+(ap+wp**2)*offsets[j]
            if j<6: wj=wp+V[j];aj=ap+wp*V[j]
            else: wj=wp;aj=ap;ao+=2*wp*V[j]
            w.append(wj);alpha.append(aj);a_o.append(ao)
            Fi.append(masses[j]*(ao+(aj+wj**2)*com[j]))
            Ni.append(inertia[j]*(aj+wj**2))
        for j in range(8):
            ds=[b for b in range(8) if j in ancestors[b]]
            if j<6:
                cor.append(sum(Ni[b]+levers[b][j]*Fi[b] for b in ds))
                gparts.append(sum(levers[b][j]*masses[b]*g for b in ds) if j!=0 else F(0))
            else:
                cor.append(sum(Fi[b] for b in ds));gparts.append(sum(masses[b]*g for b in ds))
        # The field g has dual kinetic norm <= sqrt(sum m)|gravity| via COM virtual work.
        smooth_dual=norm_g_dual+sum(dual[j]*(tau[j]+cor[j]) for j in range(8))
        e=absmax(add(q[6],q[7]));ed=absmax(add(v[6],v[7]))
        aref=Kmax*e+Bmax*ed  # I <=1, Jdot=0
        lam=aref/amin+smooth_dual*rootup(1/amin)
        rhs_norm=rootup(sum((tau[j]+gparts[j]+cor[j])**2 for j in range(8)))+rootup(F(2))*lam
        amag=rhs_norm/(h*kdmin)
        amax=print_up(amag)
        vn=[madd(vel,pt(float(h)),(-amax,amax)) for vel in v]
        qn=[madd(pos,pt(float(h)),vel) for pos,vel in zip(q,vn)]
        inside=all(lo<=qi[0] and qi[1]<=hi for (lo,hi),qi in zip(box,qn))
        signed=[min(Q(qi[0])-Q(lo),Q(hi)-Q(qi[1])) for (lo,hi),qi in zip(box,qn)]
        for j in range(8):
            rows.append(dict(source_boundary=k,destination=k+1,axis=names[j],ref_lower=refs[j][0],ref_upper=refs[j][1],
                 raw_servo_abs_bound=print_up(tau[j]),gravity_abs_bound=print_up(gparts[j]),velocity_bias_abs_bound=print_up(cor[j]),
                 exact_schur_lambda_abs_upper_N=print_up(lam),implicit_acc_abs_upper=amax,
                 v_lower=vn[j][0],v_upper=vn[j][1],q_lower=qn[j][0],q_upper=qn[j][1],
                 signed_remaining_to_face=round_toward(signed[j],False),
                 native_qualified=False,scope='analytic exact-solve enclosure with outward arithmetic; no native residual bound assumed'))
        e_allow=round_toward(min(signed)*kdmin/h,False)
        stages.append(dict(edge=[k,k+1],exact_elimination_inside=inside,limiting_axis=names[signed.index(min(signed))],
                   worst_face_remaining_normalized=round_toward(min(signed),False),
                   maximum_additional_rhs_norm_if_all_other_defects_zero=e_allow if inside else None,
                   lam_N=print_up(lam),rhs_norm=print_up(rhs_norm),acceleration_norm_bound=amax))
        if not inside:
            lower=k+1;break
        q,v=qn,vn
    assert lower>0
    csvout('conditional_tube_axes.csv',rows)
    prefixes=[]
    for k in range(247):
        for inflight in ([0,1] if k<246 else [0]):
            ix=min(246,k+inflight)
            prefixes.append(dict(stop_after_accepted_reference=k,adversarial_inflight_rows=inflight,last_accepted_row=ix,
                         final_frozen_reference_j1_rad=qref[ix,0],left_m=qref[ix,6],right_m=qref[ix,7],
                         common_native_edges_proved=1,first_unresolved_native_edge='1->2',
                         full_stop_from_this_prefix='UNPROVEN',physical_settle_step='',hold_end_step=''))
    csvout('stop_prefix_coverage.csv',prefixes)
    dump('interval_coverage.json',dict(status='PARTIAL_FIRST_NATIVE_EDGE_ONLY',route_B_full_stop='BLOCKED',initial_hash=first['initial'],
                path_hash=first['path_sha256'],continuous_geometry_lower_m=local['minimum_clearance_conservative_m'],
                input_sha256={str(p):sha(p) for p in [OUT/'first_boundary.json',ROOT/'soft_constraint_energy/whole_domain_storage.json',PARENT/'reachable_sets/zero_step_dynamics.json',PARENT/'local_safe_domain/local_safe_domain_certificate.json']},
                native_covered_boundaries=[0,1],native_covered_edges=1,first_nonpoint_edge=[1,2],
                primary_obstruction='For the next non-singleton, the exact Schur result does not bound native warmstart/finite-Newton residual and floating-point formation of new mass and right-hand side. No effective resistance residual was assumed zero.',
                accepted_reference_prefix_count=247,distinct_timing_rows=len(prefixes),
                full_native_stop_covered_prefix_count=0,all_prefix_coverage='one shared edge, no certified braking/hold horizon',
                conditional_exact_solve_stages=stages,first_conditional_overwide_destination=lower,
                physical_collision_counterexample=None,subdivision_limitation='The reported out-of-domain box is a wrapping/remainder limitation. One cannot label a corner as a reachable collision.',
                real_model_assumptions='frozen eight hinge/slide model; only one joint equality active on local box; real SPD matrices and exact equality minimizer; force clipping preserved; no binary64 solver error put to zero in native claim',
                actual_steps=0,physical_groups=0,wall_deadline=None,steps_granted=0))
    print('Native 1 edge. Exact-solve domain results:',stages,'prefix rows',len(prefixes))
if __name__=='__main__':main()
