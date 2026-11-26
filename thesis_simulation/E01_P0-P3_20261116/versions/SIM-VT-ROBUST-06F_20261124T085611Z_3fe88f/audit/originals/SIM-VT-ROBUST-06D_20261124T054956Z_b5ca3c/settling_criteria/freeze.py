"""Freeze criteria from independent parent records before opening any 06C finite-trajectory data."""
from common import *
import re, numpy as np
hcfg=sealed(HAND,'configs/control_handoff_policy.json')
worker=sealed(HAND,'source/worktree/simulation_validation/a_physics_worker.py')
hrows=sealed(HAND,'raw/hold/trajectory.jsonl')
hresult=sealed(HAND,'raw/hold/hold_result.json')
owner=sealed(PREP,'source/stop_owner.py')
cfg=read(hcfg); sc=cfg['stationarity'];bd=cfg['budget']
assert 'max_mimic_residual_m=.0005' in worker.read_text() and 'final_arm_speed_rad_s=.01' in worker.read_text()
assert sc['samples']==101 and sc['duration_s']==.2 and bd['dt_s']==.002
his=[json.loads(x) for x in hrows.read_bytes().splitlines()]
assert read(hresult)['final_whole_robot_stationary'] and len(his)==101
vq=np.array([r['robot_qvel'] for r in his]);qp=np.array([r['robot_qpos'] for r in his])
assert qp.shape==vq.shape==(101,8)
s= sc['finger_speed_m_s']; t=sc['duration_s']
policy=dict(scope='research simulation diagnostic only; finite discrete boundaries and unchanged native feedback convention',
    dt_ns=2000000,arm_speed_rad_s=[sc['arm_speed_rad_s']]*6,finger_speed_m_s=[s,s],
    common_speed_m_s=s,differential_speed_m_s=s,relative_slider_speed_m_s=2*s,
    coupling_residual_m=.0005,dwell_ns=round(t*1e9),additional_hold_ns=round(t*1e9),
    maximum_drift_by_axis=[sc['arm_window_drift_rad']]*6+[sc['finger_window_drift_m']]*2,
    maximum_feedback_skips=0,source_to_decision_sim_steps=0,
    ack_timeout_ns=int(bd['step_wall_limit_s']*1e9),feedback_timeout_ns=int(bd['progress_watchdog_s']*1e9),
    origin_files={str(f):sha(f) for f in [hcfg,worker,hrows,hresult,owner]},
    historical_control_handoff=dict(continuation=read(hresult)['continuation_of'],samples=len(his),
         per_axis_observed_max_speed=np.max(abs(vq),axis=0).tolist(),per_axis_observed_position_span=np.ptp(qp,axis=0).tolist()),
    source_explanation=dict(arm='Original worker engineering_stability_criteria across all six joints. Research transfer to a different isolated bench; no hardware validation.',
        finger='Prior CONTROL-HANDOFF protocol fixed 50 micrometres per 200 ms (5% of original 1 mm tracking band).',
        mode='Common=(L+R)/2, differential=(R-L)/2. Triangle bounds use the same per-slider speed. Absolute link equality residual |L+R| uses the original 0.5 mm compiled-worker diagnostic limit.',
        drift='Actual per-axis span throughout dwell and hold separately plus original owner drift from its dwell endpoint; no pad gap measurement.',
        additional_hold='Independent research design: require a second non-overlapping 200 ms window after dwell, same span limits as the previously frozen hold window. Thresholds not fitted to 06C graphs.',
        freshness='one sample on the identified source step, with exact ordering, no missing, no future or interpolation. Wall timeouts inherited from prior engineering budgets as software fail conditions, not guaranteed deadlines.',
        terminal='Independent finite diagnostic may pass with no invariant proof. Complete admissibility requires certified terminal membership throughout the evaluated HOLD and proven all-set invariance; log both.',
        input='No hardware. Evaluate both origin offsets 0 and 1 for possible in-flight native interval. Time since accepted freeze only; request/accept CPU ordering label separately.')
)
dump('settling_criteria/policy.json',policy)
print('frozen',sha(ROOT/'settling_criteria/policy.json'),len(his))
