"""Schedule original task-state creation on distinct actual source steps.

This is a simulation scheduling assumption, not a ROS latency calibration.
No message is retimestamped. A stopped source cannot be advanced here.
"""
import hashlib
import inspect
import io
import json
import threading
import time

from .evidence import reference, write_new
from .transport import SimulationShutdown


class TaskStateSchedule:
    def __init__(self, task, bus, output, *, wall_timeout_sec=10.):
        if bus.task_clock is None:
            raise ValueError('explicit physical task clock required')
        if not 0. < wall_timeout_sec <= 10.:
            raise ValueError('bounded stalled-source watchdog required')
        self.task, self.bus, self.output = task, bus, output
        self.wall_timeout_sec = wall_timeout_sec
        self.original = task.set_state
        self.publisher = task.pub
        self.previous_source_ns = bus.now_ns
        self.lock = threading.RLock()
        self.rows = []
        self.current = None
        self.closed = False
        output.mkdir()
        self.stream = (output/'events.jsonl').open('x', buffering=1)
        owner = self

        class ObservedPublisher:
            def __getattr__(self, name):
                return getattr(owner.publisher, name)

            def publish(self, message):
                stream = io.BytesIO()
                message.serialize(stream)
                raw = stream.getvalue()
                result = owner.publisher.publish(message)
                if owner.current is not None:
                    owner.current['publications'].append(dict(
                        stamp_ns=message.header.stamp.to_nsec(), stage=int(message.stage),
                        active=bool(message.active), state=message.state,
                        payload_sha256=hashlib.sha256(raw).hexdigest(),
                        payload_bytes=len(raw)))
                return result

        self.observer = ObservedPublisher()
        task.pub = self.observer
        task.set_state = self.call
        write_new(output/'configuration.json', dict(
            policy='original_task_state_creation_after_actual_source_step',
            original_method=reference(inspect.getsourcefile(self.original)),
            adapter=reference(__file__), source_at_install_ns=self.previous_source_ns,
            all_states_scheduled_equally=True, source_clock_advanced_by_adapter=False,
            message_bytes_or_stamps_edited=False, original_state_checks_changed=False,
            original_task_deadlines_changed=False, real_stalled_source_watchdog_sec=wall_timeout_sec,
            real_time_performance_accepted=False))

    def call(self, *args, **kwargs):
        with self.lock:
            if self.closed:
                raise SimulationShutdown('task-state scheduler closed')
            began = time.monotonic()
            before = self.bus.now_ns
            if before < self.previous_source_ns:
                raise RuntimeError('task-state source clock moved backwards')
            with self.bus.clock_condition:
                while self.bus.now_ns <= self.previous_source_ns:
                    if self.bus.stop_requested:
                        raise SimulationShutdown('actual physical source stopped')
                    left = self.wall_timeout_sec - (time.monotonic()-began)
                    if left <= 0.:
                        raise RuntimeError('TASK_STATE_PHYSICAL_SOURCE_STALLED')
                    self.bus.clock_condition.wait(min(left, .05))
                if self.bus.stop_requested:
                    raise SimulationShutdown('actual physical source stopped')
            invoked = self.bus.now_ns
            row = dict(index=len(self.rows), source_before_ns=before,
                preceding_call_source_ns=self.previous_source_ns,
                invoked_source_ns=invoked, scheduler_wait_wall_sec=time.monotonic()-began,
                publications=[])
            self.current = row
            self.previous_source_ns = invoked
            try:
                return self.original(*args, **kwargs)
            except BaseException as exc:
                row['original_exception'] = type(exc).__name__
                raise
            finally:
                row['returned_source_ns'] = self.bus.now_ns
                self.previous_source_ns = max(self.previous_source_ns, row['returned_source_ns'])
                row['total_wall_sec'] = time.monotonic()-began
                self.rows.append(row)
                self.current = None
                self.stream.write(json.dumps(row, allow_nan=False)+'\n')

    def close(self):
        with self.lock:
            if self.closed:
                return
            self.closed = True
            self.stream.close()
            write_new(self.output/'results.json', dict(
                calls=len(self.rows), events=reference(self.output/'events.jsonl'),
                source_clock_advanced_by_adapter=False, message_bytes_or_stamps_edited=False,
                original_state_checks_changed=False,
                total_scheduler_wait_wall_sec=sum(x['scheduler_wait_wall_sec'] for x in self.rows)))
            if self.task.pub is not self.observer or self.task.set_state != self.call:
                raise RuntimeError('task-state scheduler ownership changed')
            self.task.pub, self.task.set_state = self.publisher, self.original
