"""Pure evidence checks. This module cannot write controls, advance time or grant motion."""
import hashlib
import math

def digest_vector(floats):
    import struct
    return hashlib.sha256(struct.pack('<'+'d'*len(floats),*floats)).hexdigest()

def positive(x):
    return type(x) in (int,float) and math.isfinite(x) and x>0

def in_interval(x,b):
    return b is not None and b[0]<=x<=b[1] and all(math.isfinite(t) for t in (*b,x))

def closed_box_contains(cell,box):
    return len(cell)==len(box)==8 and all(math.isfinite(a) and math.isfinite(b) and c<=a<=b<=d for (a,b),(c,d) in zip(cell,box))

def restore_identity(v,spec,expected,ctrl_ref):
    if len(v)!=108 or spec!=8191: return 'state_layout_mismatch'
    if tuple(v[25:33])!=tuple(ctrl_ref):return 'CTRL_reference_mismatch'
    if digest_vector(v)!=expected:return 'full_state_mismatch'
    return 'MATCH'

def defect_check(remaining_J,storage_upper_J,delta_upper_J):
    if not positive(remaining_J) or storage_upper_J is None or not math.isfinite(storage_upper_J) or storage_upper_J<0:
        return 'storage_bound_missing'
    if delta_upper_J is None or any(v is None or not math.isfinite(v) for v in delta_upper_J):
        return 'step_defect_unbounded'
    # The calling proof must supply rigorous outward bounds; use exact binary-rational sums.
    from fractions import Fraction as F
    required=F(storage_upper_J)+sum((F(max(0.,v)) for v in delta_upper_J),F(0))
    return 'WITHIN' if required<F(remaining_J) else 'no_positive_energy_margin'

def clock_bound(published,received,sim_advance,wall_bound_ns):
    if not positive(wall_bound_ns):return 'wall_limit_missing'
    if received<published or received-published>wall_bound_ns:return 'wall_delay_exceeded'
    if sim_advance not in (0,1):return 'inflight_bound_exceeded'
    return 'WITHIN'

def finite_budget(arm_s,finger_s,dwell_s,hold_s,wall_s):
    if not positive(arm_s) or not positive(finger_s):return 'physical_settle_bound_missing'
    if not positive(dwell_s) or not positive(hold_s):return 'hold_or_dwell_missing'
    if not positive(wall_s):return 'wall_limit_missing'
    return 'FINITE_INPUTS_ONLY'
