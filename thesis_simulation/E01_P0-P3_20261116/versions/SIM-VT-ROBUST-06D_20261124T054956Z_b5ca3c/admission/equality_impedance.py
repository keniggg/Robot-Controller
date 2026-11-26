"""Whole-ellipsoid scalar Taylor bounds for the actual finger impedance branch; no simulation."""
from pathlib import Path
from fractions import Fraction as F
import math, sys
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'audit'))
from io06d import ROOT, get, verified, sha, put
U=F(1,2**53)
TINY=F(1,2**1074)
def next_float(x,direction):return float(np.nextafter(x,direction))
def hi(x):
    a=float(x);return next_float(a,math.inf) if F(a)<x else a
def lo(x):return -hi(-x)
def root_upper(x):
    a=math.sqrt(hi(x))
    while F(a)**2<x:a=next_float(a,math.inf)
    return F(a)

def gram_support(P,D,R,indices):
    # Rational LDL/forward elimination, including all coupling to the other 22 variables.
    a=[[F(float(x)) for x in row] for row in P]
    assert a==[list(row) for row in zip(*a)]
    u=[F(float(D[j])) if j in indices else F(0) for j in range(24)]
    s=F(0)
    for j in range(24):
        pivot=a[j][j];assert pivot>0
        s+=u[j]**2/pivot
        for i in range(j+1,24):
            ell=a[i][j]/pivot
            u[i]-=ell*u[j]
            for k in range(j+1,24):a[i][k]-=ell*a[j][k]
    return F(float(R))*root_upper(s)

# Track scalar reference magnitude and difference between exact-real evaluation and rounded expression.
def rnd(bound):return U*bound+TINY
def add(a,b):
    m,ea=a;n,eb=b;e=ea+eb
    return m+n,e+rnd(m+n+e)
def mul(a,b):
    m,ea=a;n,eb=b;e=m*eb+n*ea+ea*eb
    return m*n,e+rnd(m*n+e)
def div(a,b,bmin):
    m,ea=a;n,eb=b
    assert bmin>eb
    e=ea/(bmin-eb)+m*eb/(bmin*(bmin-eb))
    return m/bmin,e+rnd(m/bmin+e)
def k(x):return abs(F(x)),F(0)

def main():
    ds=verified('B','audit/frozen_inputs/a/reachable_sets/zero_step_dynamics.json')
    solver=verified('B','native_discrete_model/upstream_3.2.3/src/engine/engine_core_constraint.c')
    core=get(ds);i0,i1,width,mid,powr=map(F,core['eq_solimp'][0]);ref=core['eq_solref'][0]
    assert mid==F(1,2) and powr==2 and core['eq_data'][0][:5]==[0,-1,0,0,0]
    code=solver.read_text();assert 'y = a*power(x, solimp[4]);' in code and 'R[i+j] = mju_max' in code
    par=ROOT/'nonlinear_invariance/quiet_parameters.npz';center=get(verified('C','equilibrium/bound_candidate.json'))
    with np.load(par) as z:
        M=z['B_policy_scaled_P'];D=z['D'];rad=z['B_policy_scaled_gamma_R'][1]
        de,dv,left,right=(gram_support(M,D,rad,js) for js in [[6,7],[14,15],[6],[7]])
    l,r=map(F,center['q8'][6:]);assert l+left<0<r-right and -(l-left)<=2*(r-right) and (r+right)<=-2*(l+left)
    e0=l+r;e_abs=abs(e0)+de
    # Joint offset is zero (original joint declaration); equality with polycoef 0,-1,0,0,0.
    # Sterbenz makes subtraction of opposite slider magnitudes exact in this whole domain.
    assert e_abs<width*mid
    c=(i1-i0)/(mid*width**2)
    # Under positive time constant and dampratio these two operations define the stored native coefficients.
    t,dr=ref
    K=F(1./(float(i1)*float(i1)*t*t*dr*dr)); B=F(2./(float(i1)*t));diag=F(center['diag_approx'])
    impMax=i0+c*e_abs**2
    # Covers both signs across e=0 including the explicit zero branch.
    x=div(k(e_abs),k(width),width); y=mul(k(2),mul(x,x))
    imp=add(k(i0),mul(k(i1-i0),y)) # i1 - i0 is exact by Sterbenz
    # First subtraction 1-I and absolute value of sum of finger velocities are bounded separately.
    one_minus=(1-i0,imp[1]+rnd(1-i0+imp[1]))
    rg=div(mul(one_minus,k(diag)),(impMax,imp[1]),i0)
    edot=(dv,rnd(dv))
    aref=add(mul(k(B),edot),mul(mul(k(K),imp),k(e_abs)))
    # Exact-real second-derivative remainders on the full interval, expanded at e0.
    d2R=diag*(2*c/i0**2+8*c**2*e_abs**2/i0**3)
    impTaylor=c*de**2+imp[1]
    regTaylor=d2R*de**2/2+rg[1]
    arefTaylor=K*c*(3*abs(e0)*de**2+de**3)+aref[1]
    rMin=diag*(1-impMax)/impMax-rg[1]
    assert rMin>F(1,10**12)
    d=dict(scope='entire policy-scaled radius-one ellipsoid, all frozen yaw-reference fibers; finger scalar subexpressions only',
           identities={p.name:sha(p) for p in [par,ds,solver,verified('C','equilibrium/bound_candidate.json')]},
           equality_intended_row='joint L+R, constant offsets zero, margin zero',
           signed_position_residual_m=[lo(e0-de),hi(e0+de)],relative_to_center_radius_m=hi(de),sum_slider_velocity_abs_m_s=hi(dv),
           normalized_abs_position_upper=hi(e_abs/width),native_inner_power2_branch_upper=float(mid),
           stored_K_s2=float(K),stored_B_s=float(B),impedance_range=[lo(i0-imp[1]),hi(impMax+imp[1])],
           native_regularizer_lower=lo(rMin),
           native_rounding_error_upper={'impedance':hi(imp[1]),'regularizer':hi(rg[1]),'reference_acceleration_m_s2':hi(aref[1])},
           absolute_first_order_Taylor_remainder_upper={'impedance':hi(impTaylor),'regularizer':hi(regTaylor),'reference_acceleration_m_s2':hi(arefTaylor)},
           formula='I=i0+c*e^2. R=diag*(1-I)/I. a_ref=-B*(vL+vR)-K*(i0*e+c*e^3). Stored native constants and rounded operations bounded independently; scalar velocity sum includes rounding.',
           covers=['all q/v in this ellipsoid','both signs of common-mode residual including zero','all 24 coordinates in support solve','finite precision of audited scalar expressions'],
           remaining=['rigid-body mass/gravity/bias derivative and covariance','primal Newton/warmstart branch and rounding of entire state map','native full F_h ellipsoid inclusion'],Fh_inclusion_proved=False,integrations=0)
    put('admission/equality_submap_certificate.json',d)
    print(d['signed_position_residual_m'],d['absolute_first_order_Taylor_remainder_upper'])
if __name__=='__main__':main()
