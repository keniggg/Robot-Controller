"""Explicit process-local scheduling contrast; no clock or motion changes."""
import os
import sys

from .evidence import write_new


def validate(milliseconds, independent_phase):
    if type(milliseconds) not in (int, float) or milliseconds not in (0, .1, 1):
        raise ValueError('graph thread scheduling permits only unchanged or fixed 0.1/1ms contrasts')
    if milliseconds and not independent_phase:
        raise ValueError('graph thread scheduling contrast requires the independent closure phase')


def install(milliseconds, output, independent_phase):
    validate(milliseconds, independent_phase)
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('graph thread scheduling requires kernel isolation')
    previous = sys.getswitchinterval()
    if milliseconds:
        sys.setswitchinterval(milliseconds / 1000.)
    write_new(output / 'thread_schedule.json', dict(
        requested_ms=milliseconds, previous_sec=previous, actual_sec=sys.getswitchinterval(),
        pid=os.getpid(), scope='this isolated graph interpreter only',
        clock_functions_changed=False, physics_timestep_changed=False,
        original_deadlines_changed=False, asynchronous_commit=False,
        actual_os_scheduling_guaranteed=False,
        documentation='https://docs.python.org/3/library/sys.html#sys.setswitchinterval'))
    return previous


class HandoffCosts:
    """Bounded aggregates distinguish main-thread CPU from operation wall time."""
    def __init__(self):
        self.values = {}

    def record(self, operation, phase, wall_ns, cpu_ns, index, sim_time):
        row = self.values.setdefault(operation + '/' + phase, dict(
            calls=0, wall_ns=0, thread_cpu_ns=0, max_wall_ns=0, over_2ms=0,
            longest=None))
        row['calls'] += 1
        row['wall_ns'] += wall_ns
        row['thread_cpu_ns'] += cpu_ns
        row['over_2ms'] += int(wall_ns > 2_000_000)
        if wall_ns >= row['max_wall_ns']:
            row['max_wall_ns'] = wall_ns
            row['longest'] = dict(index=index, sim_time=sim_time,
                                  wall_ns=wall_ns, thread_cpu_ns=cpu_ns)
