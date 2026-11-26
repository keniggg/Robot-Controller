"""Normwise binary arithmetic enclosure at fixed coefficient microcell; uncertain warm spans the entire terminal projected box."""
from pathlib import Path
import sys,math
R=Path(__file__).resolve().parents[1];sys.path[:0]=[str(R/'audit'),str(R/'terminal_candidates')]
from base import *
import numpy as np
from warm_math import add,sub,mul,inv,pt,widen,dn,up
from fractions import Fraction as F
from itertools import product
def eye(a,b):return 1. if a==b else 0.
def iv_mag(a):return max(abs(t) for t in a)
def positive_eigen(H):
 # Certified Rayleigh lower bound by LDL of H-kI using exact interval80; picks greatest verified trial.
 import mpmath as mp
 sys.path.insert(0,str(D/'nonlinear_invariance'))
 from schur_verify import iv,n,ldl,lo
 mid=np.array([[(a+b)/2 for a,b in rr] for rr in H]);trial=np.linalg.eigvalsh(mid)[0]
 for frac in [.99,.95,.9,.8,.5,.25,.1,.01]:
  v=dn(trial*frac);MM=iv.matrix([[iv.mpf([a,b])-eye(i,j)*n(v) for j,(a,b) in enumerate(rr)] for i,rr in enumerate(H)])
  try:l,p=ldl(MM);return v
  except ValueError:continue
 raise RuntimeError('no positive shift')
def n2(v):return up(np.sqrt(sum(up(z*z) for z in v))*(1+1e-14))
def sup(M):return up(max(sum(abs(t) for t in rr) for rr in M)*(1+1e-14))
def process():
 ar=np.load(E/'nonlinear_invariance/native_microcell_coefficients.npz')
 def vec(k):return list(zip(ar[k+'_lo'],ar[k+'_hi']))
 M=np.array(vec('dense_M')).reshape(8,8,2);L=np.array(vec('L')).reshape(8,8,2)
 f=vec('f');Dval=vec('D')[0];aref=vec('aref')[0]
 H=[[add(tuple(M[i,j]),Dval) if min(i,j)>=6 else tuple(M[i,j]) for j in range(8)] for i in range(8)]
 lam=positive_eigen(H);hm=sup([[iv_mag(v) for v in row] for row in H]);mm=sup([[iv_mag(v) for v in row] for row in M])
 support={(r['form'],r['observable']):r for r in readrows(T/'component_support.csv')}
 W=n2([float(support['A','warm'+str(i)]['radius_upper'])/32 for i in range(8)]);fN=n2([iv_mag(v) for v in f]);dd=iv_mag(Dval);aa=iv_mag(aref)
 # Compute H-L L' componentwise with actual binary Cholesky, separately include subtraction of H and exact H=M+J'DJ.
 epsH=[]
 for i in range(8):
  row=[]
  for j in range(8):
   vv=H[i][j]
   for k in range(min(i,j)+1):vv=sub(vv,mul(tuple(L[i,k]),tuple(L[j,k])))
   row.append(iv_mag(vv))
  epsH.append(row)
 meas=sup(epsH); lfn2=up(sum(iv_mag(tuple(L[i,j]))**2 for i in range(8) for j in range(i+1))*(1+1e-14))
 # n<=8 dot and triangular substitution: each coefficient path has <32 roundings.
 # gamma64 deliberately covers both dot reorderings, subtraction and division; underflows included separately.
 u=2**-53;gamma=up(64*u/(1-64*u));bs=up(meas+(2*gamma+gamma**2)*lfn2)
 # Validate stationary acceleration via explicit interval residual of reference-literal double guess, then lambda bound.
 b=[add(fi,mul(Dval,aref)) if i>=6 else fi for i,fi in enumerate(f)]
 mid=np.array([[(a+b)/2 for a,b in rr] for rr in H]);astar=np.linalg.solve(mid,[(a+b)/2 for a,b in b]);st=[]
 for i in range(8):
  rv=b[i]
  for k in range(8):rv=sub(rv,mul(H[i][k],pt(astar[k])))
  st.append(iv_mag(rv))
 amax=up(n2(abs(astar))+n2(st)/lam)
 # g,G1,G2 normwise constants by componentwise absolute dot bounds with gamma64 and Frobenius/row-sum on symmetric |M|.
 joint=math.sqrt(2.);t=mm*W+fN+joint*dd*(joint*W+aa)
 eg=up(5*gamma*t+1e-287);e1=up(7*gamma*t+1e-287);e2=up(7*gamma*(mm+2*dd)+1e-287)
 # Hs=-g+dg+dHs; no circular magnitude assumption.
 S=up((W+amax+eg/lam)/(1-bs/lam));res_pre=up(eg+bs*S+1e-286)
 # For S>=0.99e-15, |bhat - s'g|<=e1*S, |d2 - s'Hs|<=e2*S^2. One rounding of alpha quotient.
 # |alpha-1|*S is bounded without dividing by the possibly vanishing true gradient.
 minS=0.99e-15;z=up((res_pre+e1+e2*S+1e-284/minS)/(lam-e2));dz=up(z+2*u*(S+z)+1e-285)
 alpha_times_s=up(S+dz);delta_acc=up(res_pre/lam+dz+4*u*(W+alpha_times_s)+1e-278)
 tiny_acc=up((eg+(hm+bs)*1.02e-15)/lam+1e-278)
 # For normal |q1|>=1e-120, and q2>=.5*(lam-e2)*minS^2, all positive/negative products are normal.
 # Since |alpha|=fl(|q1|/(2*q2)), fl(alpha^2*q2) <= .51*|alpha*q1| (ratio <.51 even with roundoff).
 # The first two terms sum nonpositively, and adding the same fixed q0 is monotone. p0.cost<p1.cost cannot hold.
 # For |q1|<1e-120 either alpha survives or p1 is reset to p0. In the latter case q1/S <1e-104,
 # so a0 already lies within the derived bound via S <= (res_pre+e1+1e-104)/lambda.
 reset_S=up((res_pre+e1+1e-104)/lam);reset_acc=up(res_pre/lam+reset_S)
 gs=up(hm*(res_pre/lam+dz)+8*gamma*(mm*(W+alpha_times_s)+fN+joint*dd*(joint*(W+alpha_times_s)+aa))+1e-275)
 model=get(E/'nonlinear_invariance/compiled.json');sc=1/(float(model['meaninertia'])*8)
 gtol_per_S=(1-128*u)*model['tolerance']*.01/sc
 # All cases: |fl(2*alpha*q2+q1)|/S <= 32u*(hm*S+res_pre+e1), plus subnormal rounding.
 slope=up(32*u*(hm*S+res_pre+e1)+1e-104)
 assert bs<lam and e2<lam and gs*sc<model['tolerance'] and slope<gtol_per_S
 budget=get(T/'solver_channel_budget.json');maxerr=max(tiny_acc,delta_acc,reset_acc)
 assert maxerr<budget['if_all_budget_used_for_solver_acceleration_l2_error_cap']
 # Includes both signs of q1; for tiny s CGsearch returns zero. Other cases return once at line search.
 # If q1=0, the tiny-q1 branch covers keeping the old point.
 return dict(status='PASS_SHARED_BINARY_COEFFICIENT_RESIDUAL_OVER_ALL_8D_WARM',quantifier='each of 65536 q/v fixed native encodings from microcell, all 8 warm values in entire A_R/32 warm projection; pre-warm force input requires selector WARM, certified by separate comparator below',lambda_H_lower=lam,H_2_upper=hm,M_2_upper=mm,position_control_ref_unchanged=True,stored_LLt_deviation=meas,triangular_backward_matrix_error=bs,warm_2_upper=W,stationary_acc_2_upper=amax,computed_search_2_upper=S,gradient_assembly_error=eg,directional_linear_cost_error_per_search_norm=e1,directional_curvature_error_per_search_norm_squared=e2,search_action_residual_before_line_search=res_pre,
   alpha_minus_one_times_search_norm=dz,terminal_worst_acceleration_l2_error=maxerr,tiny_search_exit_error=tiny_acc,accepted_quotient_error=delta_acc,near_zero_linear_term_reset_error=reset_acc,computed_final_scaled_gradient_upper=up(gs*sc),gradient_stop_tolerance=model['tolerance'],initial_quotient_slope_per_norm_upper=slope,initial_slope_tolerance_per_norm_lower=gtol_per_S,conditional_schur_norm_contribution=up(maxerr*budget['solver_accel_to_schur_norm_gain']),available_native_norm=budget['remaining_norm_budget_lower'],
   assumptions=['same stored M, f, R/aref and J; real H reconstructed from these binary values','16 q/v encodings enumerated; eligible warm selector comparator evaluated below','one rigid bilateral constraint, initial work buffers recomputed from chosen warm, dense Hessian, all checked native local source expressions unchanged','round-to-nearest binary64 with actual FPU operation order and native tolerance/line-search 0.01','full-set mass and bias transfer and implicitfast rounding beyond this solver channel remain distinct'],whole_native_set=False,physical_steps=0)
if __name__=='__main__':
 result=process()
 from warm_math import branch
 ar=np.load(E/'nonlinear_invariance/native_microcell_coefficients.npz');v=lambda k:list(zip(ar[k+'_lo'],ar[k+'_hi']));M=np.array(v('dense_M')).reshape(8,8,2)
 supports={(r['form'],r['observable']):r for r in readrows(T/'component_support.csv')};w=[widen((float(supports['A','warm'+str(i)]['lower'])/32,float(supports['A','warm'+str(i)]['upper'])/32),0) for i in range(8)]
 # Cost Eq in warm_math uses reciprocal; conversion to stored D interval includes native inversion/reciprocal uncertainty.
 rval=inv(v('D')[0]);wcost,scost,_=branch(M,v('f'),w,rval,v('aref')[0],v('a'),v('b')[0]);assert wcost[1]<scost[0]
 result.update(warm_cost_upper=wcost[1],smooth_cost_lower=scost[0],coefficient_receipt=sha(E/'nonlinear_invariance/native_microcell_enumeration.json'),code=sha(Path(__file__)))
 save(E/'nonlinear_invariance/native_newton_allwarm.json',result)
