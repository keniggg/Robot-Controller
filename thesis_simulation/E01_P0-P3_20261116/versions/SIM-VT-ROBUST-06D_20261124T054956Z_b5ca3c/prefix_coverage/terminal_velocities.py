"""Read the exact archived qvel at the decision boundary of each dry-run case."""
from pathlib import Path
import sys, numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'settling_criteria'))
from common import *
logs=[json.loads(v) for v in (ROOT/'prefix_coverage/raw_subcases.jsonl').read_bytes().splitlines()]
with np.load(sealed(C,'interval_transition/finite_states.npz')) as graph:
    xs=graph['frozen']
    rates=np.array([xs[r['last_reference_row'],r['diagnostic_end_boundary'],8:16] for r in logs])
result=dict(cases=len(logs),max_abs_hinge_qvel_rad_s=float(abs(rates[:,:6]).max()),
    max_abs_finger_qvel_m_s=float(abs(rates[:,6:]).max()),per_axis_absmax=abs(rates).max(axis=0).tolist(),
    source_graph=sha(C/'interval_transition/finite_states.npz'),software_subcases=sha(ROOT/'prefix_coverage/raw_subcases.jsonl'),
    interpretation='exact binary64 mathematical qvel at diagnostic HOLD end; actual strict zero is not required by the registered research condition',
    hardware_samples=0)
if '--archive' in sys.argv:dump('prefix_coverage/final_velocity_witness.json',result)
print(result)
