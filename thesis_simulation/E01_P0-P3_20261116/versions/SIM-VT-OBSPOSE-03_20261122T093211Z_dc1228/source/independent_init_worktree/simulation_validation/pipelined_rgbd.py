"""One immutable actual-state exposure in flight; no physical stepping here.

The physics owner keeps the original sampling grid and blocks at the next
exposure if necessary. The serial worker uses private MjData only. Completed
pixels retain capture time and pass all existing checks before publication.
"""
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import math
import threading
import time


class PipelinedCamera:
    def __init__(self, backend):
        if backend.remote_renderer is None:
            raise ValueError('snapshot pipeline requires the qualified remote renderer')
        self.backend = backend
        self.c = backend.c
        self.sample_hz = backend.sample_hz
        self.owner = threading.get_ident()
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='frozen-rgbd-state')
        self.pending = None
        self.private_data = None
        self.latest = self.packet = None
        self.next_time = 0.
        self.last_cycle = None
        self.owner_sim_time = 0.
        self.submitted = self.completed = 0
        self.wait_ns = self.freeze_ns = 0
        self.failure = None
        self.closed = False
        self.log = (backend.output/'rgbd_pipeline.jsonl').open('x', buffering=1)

    @property
    def fault(self):
        return self.backend.fault

    def _owner(self):
        if threading.get_ident() != self.owner:
            raise RuntimeError('RGB-D capture and publication have one physics owner')

    def _render(self, state, cycle, sequence, began):
        mj, np, model = self.c['mj'], self.c['np'], self.c['model']
        if self.private_data is None:
            self.private_data = mj.MjData(model)
        # MuJoCo's Python binding requires a writable argument even though
        # mj_setState reads it. Keep the owner's immutable evidence separate.
        mj.mj_setState(model, self.private_data, state.copy(), self.c['spec'])
        restored = np.empty_like(state)
        mj.mj_getState(model, self.private_data, restored, self.c['spec'])
        if state.tobytes() != restored.tobytes():
            raise RuntimeError('RGB-D private snapshot differs from actual captured state')
        result = self.backend.update(self.private_data, cycle, sequence, force=True,
                                     capture_monotonic_ns=began)
        return result, self.backend.packet

    def _collect(self):
        if self.pending is None:
            return
        future, record = self.pending
        tick = time.perf_counter_ns()
        try:
            latest, packet = future.result()
            if latest['simulation_time_sec'] != record['simulation_time_sec']:
                raise RuntimeError('RGB-D snapshot time changed during rendering')
            if any(latest[k] != record[k] for k in ('frame_index', 'cycle', 'sequence')):
                raise RuntimeError('RGB-D frame identity changed during rendering')
            if packet is not None and (packet[1]['simulation_time_sec'] != record['simulation_time_sec']
                    or packet[1]['stamp_ns'] != record['stamp_ns']):
                raise RuntimeError('RGB-D public packet was restamped')
            self.latest, self.packet = latest, packet
            self.completed += 1
            record.update(validated=True, owner_receive_monotonic_ns=time.monotonic_ns(),
                          owner_simulation_time_sec=self.owner_sim_time,
                          packet_available=packet is not None)
        except BaseException as exc:
            self.failure = type(exc).__name__+': '+str(exc)
            record.update(validated=False, error=self.failure)
            raise
        finally:
            self.wait_ns += time.perf_counter_ns()-tick
            self.pending = None
            self.log.write(json.dumps(record, allow_nan=False)+'\n')

    def update(self, data, cycle, sequence, force=False):
        self._owner()
        if self.closed or self.failure:
            raise RuntimeError('RGB-D pipeline closed/failed; no retry: '+str(self.failure))
        self.owner_sim_time = float(data.time)
        if self.pending is not None and self.pending[0].done():
            self._collect()
        due = force or cycle != self.last_cycle or data.time+1e-12 >= self.next_time
        if not due:
            return self.latest
        # Backpressure precedes the next capture: never queue or skip a due
        # physical exposure, and never extend its deadline by queueing it.
        self._collect()
        began = time.monotonic_ns()
        tick = time.perf_counter_ns()
        mj, np = self.c['mj'], self.c['np']
        state = np.empty(self.c['manifest']['state_size'])
        mj.mj_getState(self.c['model'], data, state, self.c['spec'])
        self.freeze_ns += time.perf_counter_ns()-tick
        record = dict(frame_index=self.submitted, cycle=cycle, sequence=sequence,
                      simulation_time_sec=float(data.time), capture_monotonic_ns=began,
                      stamp_ns=self.backend.epoch_ns+round(float(data.time)*1e9),
                      state_sha256=hashlib.sha256(state.tobytes()).hexdigest())
        state.setflags(write=False)
        self.pending = (self.pool.submit(self._render, state, cycle, sequence, began), record)
        self.submitted += 1
        self.last_cycle = cycle
        self.next_time = (math.floor(float(data.time)*self.sample_hz+1e-9)+1)/self.sample_hz
        if self.submitted == 1:
            # Original graph initialization needs the first validated packet.
            self._collect()
        return self.latest

    def metrics(self):
        self._owner()
        self._collect()
        result = self.backend.metrics()
        result['pipeline'] = dict(submitted=self.submitted, completed=self.completed,
            maximum_pending_frames=1, freeze_sec=self.freeze_ns/1e9,
            owner_wait_sec=self.wait_ns/1e9, failure=self.failure,
            original_capture_deadlines_preserved=True, sampling_grid_unchanged=True,
            source_timestamps_changed=False, worker_physical_steps=0,
            delivery_latency_calibrated=False)
        return result

    def export_packet(self):
        self._owner()
        self._collect()
        return self.backend.export_packet()

    def close(self):
        self._owner()
        if self.closed:
            return
        try:
            self._collect()
        finally:
            self.closed = True
            self.pool.shutdown(wait=True)
            self.backend.close()
            self.log.close()
