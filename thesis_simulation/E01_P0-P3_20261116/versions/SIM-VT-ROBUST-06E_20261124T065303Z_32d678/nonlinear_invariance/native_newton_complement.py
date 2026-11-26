"""Roundoff in incremental constraint force after a finite Newton step, separate from ideal-force channel."""
from pathlib import Path
import sys
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/'terminal_candidates'));from base import *
import numpy as np
def up(x):return float(np.nextafter(x*(1+1e-13),np.inf))
def main():
 src=R/'nonlinear_invariance/native_newton_transfer.json';s=get(src);u=2**-53;gm=64*u/(1-64*u)
 pars=np.load(T/'shapes.npz');W=pars['A_W'];d=pars['D'];sd=get(T/'solver_channel_budget.json')
 gq=up(np.sqrt(np.sum(np.diag(W)[:8]/d[:8]**2)));gv=up(np.sqrt(np.sum(np.diag(W)[8:16]/d[8:16]**2)))
 # J consists only of 2 unit entries. Error from twice evaluating sums, updating by alpha*J*s,
 # adding alpha*s to the two actual coordinates and multiplying by D; includes alpha=0 or initial tiny exit.
 aw=s['warm_2_upper'];motion=s['computed_search_2_upper']+s['alpha_minus_one_times_search_norm']
 eq=get(sealed(D,'admission/equality_submap_certificate.json'))
 Di=up(1/eq['native_regularizer_lower']);ar=0.062
 assert ar>max(abs(float(v[k])) for v in readrows(T/'warm_model_coefficients.csv') if v['quantity']=='aref' for k in ['lower','upper'])+eq['native_rounding_error_upper']['reference_acceleration_m_s2']
 eta=up(9*gm*Di*(np.sqrt(2)*(aw+motion)+ar)+1e-285)
 # Conditional specified native M perturbation also changes the lower bound for K by norm <=8e-7.
 km=sd['K_lower']-8e-7;kgain=up(np.sqrt(2)*.002/km)
 tail=up((gq*.002+gv)*kgain*eta)
 # Recalculate solver coefficient in the same perturbed K, allowing the new regularizer error to act via prior bound.
 ksolver=up(sd['solver_accel_to_schur_norm_gain']*sd['K_lower']/km)
 merged=up(ksolver*s['terminal_worst_acceleration_l2_error']+tail)
 save(R/'nonlinear_invariance/native_newton_complement.json',dict(conditions=s['conditioning'],incremental_scalar_constraint_force_roundoff_upper=eta,perturbed_implicit_mass_lower=km,incremental_force_schur_norm_upper=tail,combined_shared_coefficient_solver_plus_incremental_force_schur_norm_upper=merged,shared_coefficient_kkt_residual_l2_upper=up(s['H_2_upper']*s['terminal_worst_acceleration_l2_error']),source=sha(src),coefficient_generation_and_final_implicit_solver_rounding_proved=False,whole_native_set=False))
if __name__=='__main__':main()
