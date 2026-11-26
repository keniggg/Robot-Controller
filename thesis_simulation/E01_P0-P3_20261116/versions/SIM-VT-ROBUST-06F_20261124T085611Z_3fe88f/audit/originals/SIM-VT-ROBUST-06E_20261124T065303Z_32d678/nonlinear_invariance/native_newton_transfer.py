"""Replay analytic Newton estimate with verified binary Cholesky pivots on the full conditional coefficient box."""
from pathlib import Path
import sys
R=Path(__file__).resolve().parents[1];sys.path[:0]=[str(R/'audit'),str(R/'terminal_candidates'),str(R/'nonlinear_invariance')]
from base import *
import numpy as np
from warm_math import pt,add,sub,mul,div,inv,widen,dn,up
from boxes import dot
from native_newton_allwarm import n2,iv_mag,positive_eigen,sup
from fractions import Fraction
O=R/'nonlinear_invariance'
def chol(H):
 L=[[pt(0) for _ in range(8)] for row in range(8)];mins=[]
 for j in range(8):
  T=H[j][j]
  if j:T=sub(T,dot(L[j][:j],L[j][:j]))
  assert T[0]>1e-15
  mins.append(T[0]);L[j][j]=(dn(np.sqrt(T[0])),up(np.sqrt(T[1])))
  d=inv(L[j][j])
  for i in range(j+1,8):
   L[i][j]=mul(sub(H[i][j],dot(L[i][:j],L[j][:j])),d)
 return L,min(mins)
p=O/'native_newton_allwarm.py';code=p.read_text()
h=code.index(' ar=np.load(');t=code.index(' lam=positive_eigen(H)',h)
code=code[:h]+''' vals={(r['quantity'],int(r['i']),int(r['j'])):(float(r['lower']),float(r['upper'])) for r in readrows(T/'warm_model_coefficients.csv')}
 M=np.asarray([[widen(vals['M',i,j],1e-7) for j in range(8)] for i in range(8)]);f=[widen(vals['free',i,0],1e-5) for i in range(8)]
 eq=get(sealed(D,'admission/equality_submap_certificate.json'))['native_rounding_error_upper']
 Dval=inv(widen(vals['R',0,0],eq['regularizer']));aref=widen(vals['aref',0,0],eq['reference_acceleration_m_s2'])
 H=[[add(tuple(M[i,j]),Dval) if min(i,j)>=6 else tuple(M[i,j]) for j in range(8)] for i in range(8)]
 L,min_native_cholesky_pivot=chol(H);L=np.asarray(L)
'''+code[t:]
h=code.index(' meas=sup(epsH)');t=code.index(' # Validate stationary',h)
code=code[:h]+''' lfn2=up(sum(iv_mag(tuple(L[i,j]))**2 for i in range(8) for j in range(i+1))*(1+1e-14))
 # Per component of H-LL', cholFactor evaluates <=8 products/ordered terms, subtraction,
 # sqrt or reciprocal and multiply. gamma64 encloses forward reconstruction including sqrt square.
 # Thus normwise error <= gamma64 (||abs(H)|| + ||abs(L)||_F^2), even with variable L.
 u=2**-53;gamma=up(64*u/(1-64*u));meas=up(gamma*(hm+lfn2)+1e-275);bs=up(meas+(2*gamma+gamma**2)*lfn2)
'''+code[t:]
h=code.index(' amax=up(');t=code.index(' # g,G1,G2',h)
code=code[:h]+''' # A_R/32 ideal-real invariant includes warm acceleration and bounds its 2-norm by W.
 # Given explicit coefficient perturbation, residual of exact ideal acceleration in stored KKT
 # has norm <= sqrt(8)*df + 8*dm*W, with the shown conservative extras for D/aref rounding.
 # This is pointwise transfer versus the corresponding exact-real coefficient, stronger than lying somewhere in marginal outer bands.
 amax=up(W+(np.sqrt(8)*1e-5+8e-7*W+1e-12)/lam)
'''+code[t:]
code=code[:code.index("if __name__=='__main__':")]
env=dict(globals());exec(compile(code,str(p)+'{parameter-transfer}','exec'),env)
r=env['process']();r.update(status='CONDITIONAL_FULL_NATIVE_FINITE_NEWTON_WITH_SAME_STORED_COEFFICIENTS',quantifier='all A_R/32 q/v/warm and frozen yaw centers on condition of the stated per-state native coefficient bounds',conditioning='per-entry |M_native-M_ideal|<=1e-7, per-entry |free_native-free_ideal|<=1e-5 at same q,v,r; equality R/aref from validated native scalar transfer. Need credit for these errors separately in full Schur budget.',quantified_after_inputs='native dense Cholesky all positive pivots, stable solve and one-constraint finite Newton linesearch/cost and gradient exits',whole_native_set=False,anchor_code=sha(p),code=sha(Path(__file__)),ideal_receipt=sha(R/'interval_branch_bound/branch_summary.json'),conditional_selector=sha(T/'warm_selector_conditional.json'))
# Parent script assumptions for the fixed tile do not apply to the whole-box conditional transfer.
r['assumptions']=['same exact stored M,free,J,D,aref across Newton solve and error evaluation','native/ideal coefficient pointwise discrepancy bounded as above','A_R/32 correlated ideal-real invariant certificate','whole-domain conditional warm selection','binary64 one-equality original source coupled matrix and callback-free frozen scene']
save(O/'native_newton_transfer.json',r);print(r['terminal_worst_acceleration_l2_error'],r['computed_final_scaled_gradient_upper'])
