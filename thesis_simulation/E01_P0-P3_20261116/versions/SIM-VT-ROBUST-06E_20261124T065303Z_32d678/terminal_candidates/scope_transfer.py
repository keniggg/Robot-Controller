"""Transfer 06D geometry/all-axis policy into the new candidate and bound a solver-only error channel."""
from base import *
import sys
import numpy as np
sys.path.insert(0,str(D/'nonlinear_invariance'))
from schur_verify import iv,n,lo,hi,ldl,ivmat
from fractions import Fraction
def main():
 f=np.load(T/'shapes.npz');p=ivmat(f['A_P']);p0=ivmat(f['D_P']);w=ivmat(f['A_W'])
 # Strict Loewner dominance verified on the authored binary matrices.
 mult=n(.9999);_,piv=ldl(mult*p-p0)
 sup=get(sealed(D,'admission/whole_mass_certificate.json'));eq=get(sealed(D,'admission/equality_submap_certificate.json'))
 sigma=n(sup['M_minus_hD_eigenvalue_lower_in_numeric_SI_basis']);rmin=n(eq['native_regularizer_lower'])
 d=list(map(n,f['D']));h=n(.002)
 # For the same input and same exact-real coefficients, if constrained acceleration error is da,
 # dlambda=-(J da)/R. Since ||J||=sqrt(2), dv=h (M-hD)^-1 J^T dlambda.
 # ||du_i||_W / coord block <= sqrt(tr(Wblock scaled)). Apply Minkowski to q, v, warm blocks.
 gains=[iv.sqrt(sum(w[i,i]/(d[i]**2) for i in range(j,j+8))) for j in [0,8,16]]
 kv=2*h/(sigma*rmin);L=kv*(h*gains[0]+gains[1])+gains[2]
 # Independent rounded numerical value from prototype; read real oracle certificate before citing a complete transfer budget.
 allowance=(iv.sqrt(n(0.0074859375))/32-iv.sqrt(n(1.847e-6)))
 # Same-matrix real KKT residual r with J^T D J positive: ||a-a*||<=||r||/lambda_min(M)
 m=n(sup['M_eigenvalue_lower_in_numeric_SI_basis'])
 save(T/'solver_channel_budget.json',dict(scope='real algebra with exactly shared coefficients and known ideal constrained acceleration; thin direction-dependent terminal A_R/32. Roundoff in coefficient generation, force update, integrator and solver is a distinct residual.',A_inside_parent=True,directed_pivot_of_0p9999_A_minus_D=min(map(lo,piv)),M_lower=lo(m),K_lower=lo(sigma),regularizer_R_lower=lo(rmin),speed_error_gain=hi(kv),solver_accel_to_schur_norm_gain=hi(L),
  hypothesis_real_cost_upper=1.847e-6,hypothesis_cap_lower=.0074859375/1024,remaining_norm_budget_lower=lo(allowance),if_all_budget_used_for_solver_acceleration_l2_error_cap=lo(allowance/L),
  if_all_budget_used_for_exact_shared_coefficient_solver_KKT_residual_l2_cap=lo(m*allowance/L),global_native_error_proved=False,real_to_native_costs_must_combine_in_norm_not_sum_of_quadratic_costs=True,
  identity={p.name:sha(p) for p in [T/'shapes.npz',D/'admission/whole_mass_certificate.json',D/'admission/equality_submap_certificate.json']}))
if __name__=='__main__':main()
