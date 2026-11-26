"""One original diagnostic rollout with read-only complete contact forces.

This entry cannot qualify a model or enter the task state machine. It observes
the existing post-step measurement; no additional solve, step or state write.
"""
import gzip
import json
import os
from pathlib import Path
import sys
import time

from .evidence import reference, write_new


class ContactForceObserver:
    def __init__(self, output):
        self.output = Path(output)
        self.path = self.output/'contact_forces.jsonl.gz'
        self.stream = gzip.open(self.path, 'xt', compresslevel=1)
        self.calls = self.wall_ns = 0
        self.last = None

    def capture(self, r, measured):
        key = (r.phase, r.steps)
        if r.phase not in ('closing', 'lift') or key == self.last:
            return
        tick = time.perf_counter_ns()
        mj, np, m, d = r.mj, r.np, r.m, r.d
        spec = int(mj.mjtState.mjSTATE_INTEGRATION)
        before = np.empty(mj.mj_stateSize(m, spec)); after = np.empty_like(before)
        mj.mj_getState(m, d, before, spec)
        contacts = []
        for index, c in enumerate(d.contact):
            b1, b2 = int(m.geom_bodyid[c.geom1]), int(m.geom_bodyid[c.geom2])
            if r.target not in (b1, b2):
                continue
            force = np.empty(6); mj.mj_contactForce(m, d, index, force)
            sign = 1. if b2 == r.target else -1.
            rotation = c.frame.reshape(3, 3).T
            world_force = sign*(rotation@force[:3])
            world_torque = sign*(rotation@force[3:])
            moment = np.cross(c.pos-d.xpos[r.target], world_force)+world_torque
            original = measured['contacts'][index]
            if original['normal_force_n'] != float(force[0]):
                raise RuntimeError('contact observer does not match original measurement')
            contacts.append(dict(bodies=[r.body_names[b1], r.body_names[b2]],
                geom_ids=[int(c.geom1), int(c.geom2)], dimension=int(c.dim),
                friction=c.friction.tolist(), force_torque_contact_frame=force.tolist(),
                force_on_target_world=world_force.tolist(),
                moment_on_target_about_com_world=moment.tolist(),
                position_world=c.pos.tolist(), distance_m=float(c.dist)))
        mj.mj_getState(m, d, after, spec)
        if not np.array_equal(before, after):
            raise RuntimeError('contact observer changed integration state')
        row = dict(step=r.steps, phase=r.phase, simulation_time_sec=float(d.time),
            contacts=contacts, original_gripper=measured['gripper'],
            original_classification=measured['classification'],
            object_position_world=d.xpos[r.target].tolist(),
            additional_forward_calls=0, additional_step_calls=0,
            integration_state_unchanged=True)
        self.stream.write(json.dumps(row, allow_nan=False, separators=(',', ':'))+'\n')
        self.last = key; self.calls += 1
        self.wall_ns += time.perf_counter_ns()-tick

    def close(self):
        self.stream.close()
        write_new(self.output/'contact_force_observer.json', dict(schema=1,
            implementation=reference(__file__), trace=reference(self.path),
            measurements=self.calls, observer_wall_sec=self.wall_ns/1e9,
            scope='read-only post-step contact-force diagnostic; not gate qualification',
            physical_parameters_changed=False, additional_forward_calls=0,
            additional_step_calls=0, full_task_success=None))


def main():
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('kernel isolation required')
    if len(sys.argv) < 2 or sys.argv[1] != 'diagnostic':
        raise ValueError('contact-force observer supports one diagnostic only, never qualification')
    from . import a_twin_evaluator
    observer = ContactForceObserver(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    original = a_twin_evaluator._Rollout.measure
    def measured(r):
        value = original(r)
        observer.capture(r, value)
        return value
    a_twin_evaluator._Rollout.measure = measured
    try:
        a_twin_evaluator.main()
    finally:
        a_twin_evaluator._Rollout.measure = original
        observer.close()


if __name__ == '__main__':
    main()
