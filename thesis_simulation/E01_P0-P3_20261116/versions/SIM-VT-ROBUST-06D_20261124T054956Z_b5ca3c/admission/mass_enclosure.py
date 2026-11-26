"""Analytical whole-cell mass-matrix interval and positive-pivot lower bounds.
Use exact-real rigid kinematics at compiled model parameters. Native execution is unavailable.
"""
import os, sys
from pathlib import Path
import numpy as np
from fractions import Fraction
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'audit'))
from io06d import ROOT,get,verified,sha,rows,put
official=verified('B','discrete_energy_defect/prove_first_energy.py')
sys.path.insert(0,str(official.parent))
import prove_first_energy as e
iv=e.iv
def ldl(M,floor):
    a=[[v-(floor if i==j else 0) for j,v in enumerate(row)] for i,row in enumerate(M)]
    piv=[]
    for k in range(8):
        if not a[k][k].a>0:return None
        piv.append(e.enclose(a[k][k]))
        for i in range(k+1,8):
            for j in range(i,8):
                a[j][i]=a[j][i]-a[j][k]*a[i][k]/a[k][k]
                a[i][j]=a[j][i]
    return piv

def lower(M):
    lo=Fraction(0);hi=Fraction(1)
    assert ldl(M,e.exact(lo))
    for _ in range(36):
        p=(lo+hi)/2
        if ldl(M,e.exact(p)):lo=p
        else:hi=p
    return float(lo),ldl(M,e.exact(lo))

def main():
    src=ROOT/'nonlinear_invariance/all_axis_support.csv'
    obs={r['observable']:float(r['support_upper']) for r in rows(src) if r['candidate']=='B_policy_scaled' and r['kind']=='geometry'}
    assert len(obs)==8
    b=get(verified('C','equilibrium/bound_candidate.json'))
    qp=np.repeat(np.array(b['q8'])[:,None],247,axis=1)
    with np.load(verified('C','equilibrium_search/bench_path.npz')) as f:qp[0]=f['ref'][:,0]
    q=[e.enclose(iv.mpf([e.exact(float(qp[i].min())).a,e.exact(float(qp[i].max())).b])+iv.mpf([-obs['q'+str(i)],obs['q'+str(i)]])) for i in range(8)]
    cols=[e.energy(dict(q=q,v=[int(i==j) for i in range(8)]),components=True) for j in range(8)]
    # Rigid-body Jacobian via virtual unit velocity; I is principal inertia in the body frame.
    M=[[sum(body_i[0]*e.dot(body_i[2],body_j[2])+sum(I*x*y for I,x,y in zip(body_i[1],body_i[3],body_j[3]))
         for body_i,body_j in zip(cols[i],cols[j])) for j in range(8)] for i in range(8)]
    model=e.m
    assert (model.dof_armature==0).all() and np.all(model.dof_damping==0)
    # The frozen velocity law on this cell is unsaturated: test the maximum deviation
    # of the raw affine force from each coordinate's actual limit over all fibers.
    cap={r['observable']:float(r['support_upper']) for r in rows(src) if r['candidate']=='B_policy_scaled' and r['kind']=='speed'}
    raw_bounds=[]
    for i in range(8):
        ref=b['reference_q8'][i];qstar=b['q8'][i]
        spring=e.exact(b['kp'][i])*(e.exact(ref)-e.exact(qstar))
        var=e.exact(b['kp'][i])*e.exact(obs['q'+str(i)])+e.exact(b['kv'][i])*e.exact(cap['v'+str(i)])
        rng=e.enclose(spring+iv.mpf([-var.b,var.b]))
        assert b['force_range'][i][0]<rng[0] and rng[1]<b['force_range'][i][1]
        raw_bounds.append(rng)
    h=e.exact(float(model.opt.timestep))
    H=[[x+(h*e.exact(b['kv'][i]) if i==j else 0) for j,x in enumerate(row)] for i,row in enumerate(M)]
    m0,piv=lower(M);h0,pivh=lower(H)
    out=dict(scope='all 247 policy-scaled ellipsoid fibers; enclosing joint-position box; exact-real analytic rigid kinematics and original gains; outward rounded 70-decimal-digit interval Gram matrix and symmetric elimination',
             inputs={str(p.name):sha(p) for p in [src,official,verified('C','equilibrium/bound_candidate.json'),verified('C','equilibrium_search/bench_path.npz')]},
             axes=['rad']*6+['m']*2,minimum_geometry_pair_clearance_m=get(verified('C','geometry_binding/binding.json'))['continuous_lower_m'],
             qbox=q,raw_actuator_effort_range_Nm_or_N=raw_bounds,unclipped_affine_servo_force=True,real_mass_matrix=[[e.enclose(x) for x in row] for row in M],
             M_eigenvalue_lower_in_numeric_SI_basis=m0,shifted_M_LDL_pivots=piv,M_minus_hD_eigenvalue_lower_in_numeric_SI_basis=h0,shifted_M_minus_hD_LDL_pivots=pivh,
             implicit_velocity_derivatives='frozen implicitfast; native servo and ordinary damping terms; no fluid/tendon damping (see 06C verified ABI)',
             native_CRB_intermediate_floating_rounding_bounds=None,full_nonlinear_invariance=False,physical_steps=0)
    put('admission/whole_mass_certificate.json',out);print(m0,h0)
if __name__=='__main__':main()
