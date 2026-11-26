"""Necessary bounds on already enclosed consecutive states; no invariance or rate assumption."""
import csv
from fractions import Fraction as F
import math,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'audit'))
from sources import j, ROOT, save, write_rows, verified
def upward(x):
 y=float(x)
 if F(y)<x:
  import numpy as np
  return float(np.nextafter(y,float('inf')))
 return y
def main():
 b=j(ROOT/'local_geometry_binding/binding.json')['box']
 eq=j(ROOT/'settling_bounds/static_equilibrium.json')
 d=j(verified('a','reachable_sets/zero_step_dynamics.json'))
 h=F(d['timestep_s']);u=F(1,2**53);eta=F(1,2**1074)
 rows=[]
 for i,(lo,hi) in enumerate(b):
  # q+ = RN(q + RN(h*v+)); include subnormal absolute errors, even if no subnormal is expected.
  a,z=F(lo),F(hi)
  rad=(z-a+u*max(abs(a),abs(z))/(1-u)+eta/(1-u)+eta)/(h*(1-u))
  rows.append(dict(axis=i+1,unit='rad' if i<6 else 'm',closed_box_min=lo,closed_box_max=hi,
   conditional_abs_velocity_upper=upward(rad),conditional_discrete_finite_difference_acceleration_upper=upward(2*rad/h),
   native_instantaneous_acceleration_at_x0=d['static']['qacc_at_exact_rest_with_matching_reference'][i],
   max_servo_effort=d['force_range'][i][1],qualified_native_all_phase_velocity_upper='',
   qualified_native_all_phase_acceleration_upper='',qualification='v requires two enclosed boundaries, difference requires three; cannot certify keeping next q in domain'))
 write_rows('settling_bounds/conditional_kinematics.csv',rows)
 witness=[dict(allowed_request_deadline_wall_ns=n,request_at_ns=0,callback_at_ns=n+1,sim_steps_before_callback=0,late_by_ns=1,
    scope='admissible scheduler delay without real-time scheduling guarantee, mathematical witness only') for n in (10**6,10**7,10**8,10**9)]
 write_rows('settling_bounds/wall_clock_counterexamples.csv',witness)
 save('settling_bounds/settling_times.json',dict(arm_settled_upper_sim_s=None,finger_settled_upper_sim_s=None,
    all_settled_upper_sim_s=None,hold_end_upper_sim_s=None,wall_accept_upper_s=None,
    positive_dynamic_budget=False,initial_qdd_is_not_effective_implicit_acceleration=True,
    projected_equilibrium_offsets=eq['equilibrium_points'][0]['offset_q8'],subset_logic='contained positions at two past steps bound implied past velocity; no next-step invariance',
    physical_contract='No physical group-velocity, slide differential-speed, positive dwell, hold drift or qualified finite observation horizon; EightAxisOwner.observe raises physical_settling_criteria_unbound when policy absent',
    wall_clock_scope='For any putative positive finite deadline T an OS pause of T+1 ns is consistent with the current interface. This does not advance simulation.',
    synchronous_published_old_additional_steps=0,maximum_already_inflight=1,actual_stop_trial_count=0))
if __name__=='__main__':main()
