"""A single archived eight-axis owner observes freshly read private data. No native writer exists."""
from common import *
import time
def exercise(s,req,fault):
    src(P,'source/stop_owner.py');src(P,'source/stop_owner_adapter.py')
    sys.path.insert(0,str(P/'source'))
    from stop_owner import EightAxisOwner,Clock
    from stop_owner_adapter import ReferenceSchedule
    from bench_clock import read_clock
    ids=req['identities'];path=src(E,'bench_single_axis/bench_path.npz')
    sched=ReferenceSchedule.from_frozen_path(path,ids['bench_path_hash'])
    f=s.feedback();identity=dict(model_hash=ids['model_hash'],scene_hash=ids['scene_hash'],path_hash=ids['bench_path_hash'],source_state_hash=ids['initial_state_hash'],trial_id=req['trial'])
    clock=lambda:Clock(0,round(float(f[0])*1e9),time.monotonic_ns())
    kwargs=dict(policy=None,authorization=dict(scope='software_dry_run',trial_id=req['trial'],path_hash=ids['bench_path_hash']))
    owner=EightAxisOwner(identity,sched,clock(),**kwargs)
    try:EightAxisOwner(identity,sched,clock(),**kwargs)
    except ValueError as exc:duplicate=str(exc)
    else:raise RuntimeError('SECOND_OWNER_ALLOWED')
    original=tuple(sched.at(0));assert tuple(f[17:])==original
    observed=owner.observe(clock(),identity,q=f[1:9],dq=f[9:17],reference_echo=f[17:])
    if observed.get('reason'):raise RuntimeError(observed)
    lease=owner.lease();request=owner.request_stop('06F_STOP','all',clock(),identity)
    freeze=owner.accept_stop('06F_STOP',clock(),identity)
    seq1=owner.advance(lease,clock(),identity,producer='arm')
    seq2=owner.advance(lease,clock(),identity,producer='fingers')
    dup=owner.request_stop('06F_SECOND','fingers',clock(),identity)
    after=s.feedback();assert (after==f).all() and tuple(freeze['q_reference8'])==original
    if any(i['event']!='stale_reference' for i in (seq1,seq2)) or dup['event']!='duplicate_stop' or owner.lease() is not None:raise RuntimeError('reference_fence_failed')
    if not freeze['stop_latched']:raise RuntimeError('stop_not_latched')
    return dict(accepted_request=request['event'],freeze=freeze['event'],latched=True,duplicate_stop=dup['event'],
        old_ticket=seq1['event'],old_ticket_again=seq2['event'],new_lease_after_stop=False,duplicate_owner_refusal=duplicate,
        restored_ctrl_eq_software_reference=True,frame_owner_observed=observed['event'],reference_before=original,reference_after=freeze['q_reference8'],
        source_clock=clock().sim_ns,requested_ns=request['wall_time_ns'],freeze_ns=freeze['wall_time_ns'],held_q_after=after[1:9].tolist(),
        source_step=0,software_reference_advances=0,inflight_06f_native_edges=0,physical_eight_axis_writers=0)
