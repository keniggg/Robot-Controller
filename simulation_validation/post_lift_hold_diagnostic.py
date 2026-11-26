"""One prediction followed by five seconds holding its unchanged final ctrl.

This measurement-only extension is never a qualification or a task entry.
It reuses every original rollout control, collision, limit and time check.
"""
import math
import os
from pathlib import Path
import sys

from .evidence import reference, write_new

HOLD_SECONDS = 5.


def hold_after_lift(original):
    def lifted(r, settled, close_samples):
        response = original(r, settled, close_samples)
        if response.get('lift_success') is not True:
            return response
        mj, np, m, d = r.mj, r.np, r.m, r.d
        initial_time = float(d.time)
        initial_step = r.steps
        held = d.ctrl[r.actuators].copy()
        state = np.empty(mj.mj_stateSize(m, mj.mjtState.mjSTATE_INTEGRATION))
        mj.mj_getState(m, d, state, mj.mjtState.mjSTATE_INTEGRATION)
        path = r.output/'post_lift_checkpoint.bin'
        with path.open('xb') as stream:
            stream.write(state.tobytes())
        origin = float(r.last['object_position_m'][2])
        count = int(math.ceil(HOLD_SECONDS / m.opt.timestep))
        measured = dict(schema=1, scope='five-second post-lift measurement; no independent hold acceptance predicate',
            required_sim_sec=HOLD_SECONDS, initial_simulation_time_sec=initial_time,
            initial_step=initial_step, source_lift_success=True, checkpoint=reference(path),
            held_ctrl=held.tolist(), initialized_again=False, complete=False,
            samples=0, two_sided_samples=0, lost_contact_samples=0, support_contact_samples=0,
            initial_object_position_m=r.last['object_position_m'], final_object_position_m=None,
            minimum_object_z_m=origin, maximum_object_z_m=origin,
            maximum_support_normal_force_n=0., hold_success=None, full_task_success=None,
            hardware_calibrated=False, original_deadline_extended=False)
        try:
            for _ in range(count):
                row = r.advance(held, 'lift_hold', allow_finger=True)
                if not np.array_equal(d.ctrl[r.actuators], held):
                    raise RuntimeError('post-lift hold changed its frozen control')
                measured['samples'] += 1
                opposed = bool(row['classification']['two_sided'])
                measured['two_sided_samples'] += int(opposed)
                measured['lost_contact_samples'] += int(not opposed)
                force = float(row['support_normal_force_n'])
                measured['support_contact_samples'] += int(force > 0.)
                measured['maximum_support_normal_force_n'] = max(measured['maximum_support_normal_force_n'], force)
                z = float(row['object_position_m'][2])
                measured['minimum_object_z_m'] = min(measured['minimum_object_z_m'], z)
                measured['maximum_object_z_m'] = max(measured['maximum_object_z_m'], z)
            measured['complete'] = True
            r.stages.append('post_lift_hold_measurements_completed')
        finally:
            measured.update(final_simulation_time_sec=float(d.time), final_step=r.steps,
                            final_object_position_m=r.last['object_position_m'])
            write_new(r.output/'post_lift_hold.json', measured)
        response['post_lift_hold_measurements'] = measured
        return response
    return lifted


def main():
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('kernel isolation required')
    if len(sys.argv) < 2 or sys.argv[1] != 'diagnostic':
        raise ValueError('post-lift hold is diagnostic only; no model qualification')
    from . import a_twin_evaluator, contact_force_diagnostic
    original = a_twin_evaluator._Rollout.lift
    a_twin_evaluator._Rollout.lift = hold_after_lift(original)
    try:
        contact_force_diagnostic.main()
    finally:
        a_twin_evaluator._Rollout.lift = original


if __name__ == '__main__':
    main()
