"""Original bounded stationary sampler over real detached prediction feedback.

Only transport/time providers are substituted. The original method's bytecode,
2s sampling limit, 50ms polling and complete 300ms stationary guard are retained.
This does not create a gateway, epoch, SDK acknowledgement or motion authority.
"""
import math
import threading
import time
from types import FunctionType,SimpleNamespace

from .evidence import reference
from .isolation import WORKSPACE
from .replay import original_module

SOURCE='src/alicia_flexible_grasp_supervisor/scripts/motion_gateway_node.py'


def wait_stationary_prediction(rollout,phase,*,prediction_source_clock=False):
    module=original_module('_prediction_stationary_source',SOURCE)
    original=module.MotionGateway._endpoint_following_snapshot
    began=time.monotonic();start_sim=float(rollout.d.time);start_step=rollout.steps
    after_ns=round(start_sim*1e9)+1
    history=dict(sdk=[],accepted=[])
    owner=SimpleNamespace(_endpoint_feedback_lock=threading.RLock(),
        _endpoint_feedback_history=history)
    polls=[]
    def refresh():
        rollout.check_time()
        if float(rollout.d.time)-start_sim>2.+1e-9:
            raise RuntimeError('diagnostic stationary sampling simulation horizon exceeded')
        def message(row,frame,values,names):
            ns=row['simulation_time_ns']+1
            return SimpleNamespace(header=SimpleNamespace(frame_id=frame,
                stamp=SimpleNamespace(to_nsec=lambda:ns)),name=list(names),position=list(values))
        history['sdk']=[message(r,'sdk_transmitted',r['ctrl'][:6],rollout.owner.arm_names)
            for r in rollout.reference_history]
        history['accepted']=[message(r,'sdk_measured',list(r['qpos'][:6])+[r['qpos'][7]-r['qpos'][6]],
            rollout.owner.arm_names+('right_finger',)) for r in rollout.reference_history]
    def advance(seconds):
        # This is simulated waiting with unchanged ctrl, not a fabricated sample.
        if not math.isfinite(seconds) or not 0.<seconds<=.05+1e-12:
            raise ValueError('original bounded polling interval required')
        polls.append(dict(step=rollout.steps,simulation_time_sec=float(rollout.d.time),requested_sec=seconds))
        for _ in range(math.ceil(seconds/float(rollout.m.opt.timestep))):
            rollout.advance(rollout.targets,phase+'_reference_hold')
        refresh()
    refresh()
    namespace=dict(original.__globals__)
    namespace['rospy']=SimpleNamespace(is_shutdown=lambda:False,
        get_time=lambda:(round(float(rollout.d.time)*1e9)+1)*1e-9,sleep=advance)
    if prediction_source_clock:
        # This local predicate tracks detached prediction motion. The actual
        # parent task clock and the existing prediction wall/cancel watchdog
        # stay independent of this clock. Only completed steps advance it.
        start_ns = round(start_sim * 1e9)
        def elapsed_motion():
            return (round(float(rollout.d.time) * 1e9) - start_ns) * 1e-9
        namespace['time'] = SimpleNamespace(monotonic=elapsed_motion)
    method=FunctionType(original.__code__,namespace,original.__name__,original.__defaults__,original.__closure__)
    method.__kwdefaults__=original.__kwdefaults__
    audit=dict(source=reference(WORKSPACE/SOURCE),method='MotionGateway._endpoint_following_snapshot',
        original_function_code_reused=True,wall_budget_sec=2.,simulation_horizon_sec=2.,
        original_stationary_guard_unchanged=True,authenticated_driver_evidence=False,
        diagnostic_only=True,start_step=start_step,after_ns=after_ns,polls=polls)
    if prediction_source_clock:
        audit.pop('wall_budget_sec')
        audit.update(original_sampling_budget_sec=2.,
            sampling_deadline_clock='actual_detached_prediction_steps',
            independent_rollout_wall_and_cancel_checks_retained=True)
    try:
        sample=method(owner,rollout.owner.fk,1,None,after_ns=after_ns,context_validator=refresh)
        # Revalidate through the existing prediction provenance/identity checks.
        captured=rollout.capture_stable_prediction_reference(phase=phase+'_reference_capture')
        for key in ('sdk_stamp_ns','accepted_stamp_ns','sdk_positions_rad','accepted_positions_rad'):
            if sample[key]!=captured[key]:raise ValueError('prediction feedback changed during capture')
        audit['passed']=True
        captured['original_bounded_sampler']=audit
        return captured
    except BaseException as exc:
        audit.update(passed=False,error=dict(type=type(exc).__name__,message=str(exc)));raise
    finally:
        audit.update(wall_sec=time.monotonic()-began,end_step=rollout.steps,
            simulation_wait_sec=float(rollout.d.time)-start_sim,
            explicit_host_sleep_sec=0.)
        from .evidence import write_new
        write_new(rollout.output/(phase+'_stationary_sampling.json'),audit)
