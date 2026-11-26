"""Optional CPU yielding before task motion, with unchanged simulation steps."""
import math


def initial_targets_match(current, initial):
    """Representation-only comparison for scheduling, never motion authority."""
    import numpy as np
    current=np.asarray(current,dtype=float);initial=np.asarray(initial,dtype=float)
    if current.shape!=(8,) or initial.shape!=(8,) or not np.isfinite(current).all() or not np.isfinite(initial).all():
        return False
    # Source gap -> half-gap arithmetic can change the last bit of held
    # finger targets. Eight ulps cover that representation, not a joint move.
    allowance=8.*np.spacing(np.abs(initial))
    return bool(np.all(np.abs(current-initial)<=allowance))


def validate_delay(value, *, closure_phase):
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not math.isfinite(value) or value not in (0., 20.)):
        raise ValueError('idle planning contrast must be 0 or 20 real milliseconds')
    if value and closure_phase is not True:
        raise ValueError('idle scheduling requires the explicit isolated closure phase')


def idle_delay_seconds(milliseconds, snapshot, *, initial_targets_unchanged):
    """No commands, source clock, sensor cadence or deadlines are modified.

    Only the completed graph reply's initial planning phase permits a yield.
    A newly arriving motion can wait at most this one real sleep before the
    next unchanged physics/command exchange; source time never jumps ahead.
    """
    validate_delay(milliseconds, closure_phase=True)
    if not milliseconds or initial_targets_unchanged is not True:
        return 0.
    if not isinstance(snapshot, dict):
        return 0.
    status = snapshot.get('status', {})
    if (snapshot.get('phase') != 'production_sensor_and_planning_integration'
            or not isinstance(status, dict)
            or status.get('planning_requested') is not True
            or status.get('task_start_requested') is not False
            or status.get('autonomous_grasp_started') is not False
            or snapshot.get('start_response') is not None):
        return 0.
    return milliseconds / 1000.
