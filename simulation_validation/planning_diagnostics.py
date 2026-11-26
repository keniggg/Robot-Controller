"""Transparent, bounded measurement of original planning/geometry calls.

No verdict, argument, clock, deadline or exception is changed. Nested timings
overlap and must not be added together. Wire receipts retain actual source
stamps. This is evidence instrumentation, not a planning implementation.
"""
from functools import wraps
import io
import json
from pathlib import Path
import threading
import time

from .evidence import plain, reference, write_new


class PlanningDiagnostics:
    def __init__(self, bus, output, remote=None):
        self.bus = bus
        self.output = Path(output)
        self.output.mkdir()
        self.log = (self.output/'calls.jsonl').open('x', buffering=1)
        self.lock = threading.RLock()
        self.restore = []
        self.sequence = 0
        self.samples = {}
        self.pending = {}
        self.closed = False
        self.instrumentation_wall_ns = 0
        self.gate_context = None
        self.gate_count = 0
        self.observation_support_count = 0
        self.observation_support_record_errors = []
        self.observation_search_capture = None
        self.registration_capture = None
        self._progress_cache=dict(pending=[],completed={})
        if remote is not None:
            from .registration_capture import RegistrationCapture
            self.registration_capture = RegistrationCapture(remote, self.output/'registration')
            from .observation_search_capture import ObservationSearchCapture
            self.observation_search_capture = ObservationSearchCapture(
                self.output/'observation_search', bus.get_param('/robot_description'))
            context = remote._normalize_tabletop_candidate.__func__.__globals__
            original = context['evaluate_explicit_candidate']
            self.gate_context = (context, original)
            context['evaluate_explicit_candidate'] = self.capture_gate(original)
            old = remote._observation_following_support_evaluation
            self.restore.append((remote, '_observation_following_support_evaluation', old))
            remote._observation_following_support_evaluation = self.capture_observation_support(old)
        import alicia_flexible_grasp.robot.finger_cad_separation as cad
        import alicia_flexible_grasp.robot.contact_sequence_precheck as contact
        from .diagnostic_store import IsolatedDiagnosticStore
        store=IsolatedDiagnosticStore(self.output/'contact_replay_receipts')
        self.restore.append((contact,'_ContactReplayLogStore',contact._ContactReplayLogStore))
        contact._ContactReplayLogStore=lambda:store
        write_new(self.output/'storage_transport.json',dict(schema=1,
            original_encoder=reference(__import__('inspect').getfile(type(store).__bases__[0])),
            isolated_adapter=reference(__import__('inspect').getfile(type(store))),
            physical_output_binding=store.binding,root=str(store.root),
            scope='diagnostic storage transport only; no safety verdict or algorithm changed'))
        for owner, name in ((cad, '_full_axis_features'), (cad, '_full_axis_separation'),
                            (cad.FingerCadModel, 'separation'),
                            (contact, 'validate_observation_trajectory'),
                            (contact, 'validate_contact_prediction'),
                            (contact, 'validate_selected_pregrasp_path')):
            old = getattr(owner, name)
            self.restore.append((owner, name, old))
            setattr(owner, name, self.wrap(name, old))
        # Save real serialized inputs/replies from original service handlers.
        # Registration is complete before the async worker starts.
        for name in ('/supervisor/check_contact_sequence', '/supervisor/check_pose_sequence_strict',
                     '/supervisor/check_observation_pose_strict'):
            if name not in bus.services:
                raise RuntimeError('required diagnostic service is absent: '+name)
            old = bus.services[name]
            bus.services[name] = self.wrap(name, old, wire=True)

    def capture_observation_support(self, fn):
        """Record completed original verdicts with lossless ticket array refs."""
        from .support_diagnostic_codec import Codec, CODEC
        @wraps(fn)
        def invoke(prepared, candidate, target):
            original_wall = time.perf_counter_ns()
            original_cpu = time.thread_time_ns()
            result = fn(prepared, candidate, target)
            original_cpu = time.thread_time_ns() - original_cpu
            original_wall = time.perf_counter_ns() - original_wall
            began = time.perf_counter_ns()
            with self.lock:
                lock_wait_ns = time.perf_counter_ns() - began
                self.observation_support_count += 1
                if not self.closed and self.observation_support_count <= 256:
                    try:
                        source_stamp_ns = self.bus.now_ns
                        codec = Codec(self.output)
                        ticket = codec.measured('encode_ticket_total',
                            lambda: codec.encode(prepared.ticket, ticket_arrays=True))
                        encoded_result = codec.measured('encode_result_total',
                            lambda: codec.encode(result, ticket_arrays=False))
                        record = codec.write_record(
                            self.output/('observation_support_%04d.json' % self.observation_support_count),
                            dict(schema=2, diagnostic_codec=CODEC, source_stamp_ns=source_stamp_ns,
                                 ticket=ticket, result=encoded_result,
                                 verdict_modified=False, execution_authority=False))
                        # This small receipt measures completed diagnostic work.
                        # It cannot change the original result or authorize work.
                        write_new(self.output/('observation_support_%04d_metrics.json' % self.observation_support_count),
                            dict(schema=1, record=record, original_call_wall_ns=original_wall,
                                 original_call_thread_cpu_ns=original_cpu,
                                 recorder_lock_wait_ns=lock_wait_ns,
                                 completed_record_wall_ns=time.perf_counter_ns()-began,
                                 metrics_receipt_write_excluded=True, **codec.metrics()))
                    except Exception as exc:
                        error=dict(sequence=self.observation_support_count,source_stamp_ns=self.bus.now_ns,
                            error=type(exc).__name__+': '+str(exc),original_result_preserved=True,
                            diagnostic_recording_complete=False,execution_authority=False)
                        if not hasattr(self,'observation_support_record_errors'):
                            self.observation_support_record_errors=[]
                        self.observation_support_record_errors.append(error)
                        try:
                            write_new(self.output/('observation_support_%04d_error.json'%self.observation_support_count),error)
                        except Exception:
                            pass
                self.instrumentation_wall_ns += time.perf_counter_ns()-began
            return result
        return invoke

    def capture_gate(self, fn):
        """Record early rejection geometry, without changing inputs or verdicts.

        Large sensor arrays are losslessly deduplicated into NPY files. At
        most 128 calls are retained; that is a diagnostic storage bound only.
        Nonfinite result metrics remain explicit strings, never fake numbers.
        """
        import hashlib
        import math
        import numpy as np
        def encode(value):
            if isinstance(value, np.ndarray) and value.size > 128:
                buffer = io.BytesIO()
                np.save(buffer, value, allow_pickle=False)
                data = buffer.getvalue()
                path = self.output/('gate_array_'+hashlib.sha256(data).hexdigest()+'.npy')
                if not path.exists():
                    with path.open('xb') as stream: stream.write(data)
                return dict(array=reference(path), dtype=str(value.dtype), shape=list(value.shape))
            if isinstance(value, str) and len(value) > 2048:
                data = value.encode('utf-8')
                path = self.output/('gate_text_'+hashlib.sha256(data).hexdigest()+'.txt')
                if not path.exists():
                    with path.open('xb') as stream: stream.write(data)
                return dict(text=reference(path))
            value = plain(value)
            if isinstance(value, float) and not math.isfinite(value):
                return dict(nonfinite=str(value))
            if isinstance(value, dict): return {k:encode(v) for k,v in value.items()}
            if isinstance(value, list): return [encode(v) for v in value]
            return value
        @wraps(fn)
        def invoke(*args, **kwargs):
            result = fn(*args, **kwargs)
            began = time.perf_counter_ns()
            with self.lock:
                self.gate_count += 1
                if not self.closed and self.gate_count <= 128:
                    write_new(self.output/('candidate_gate_%04d.json'%self.gate_count),
                        dict(schema=1, source_stamp_ns=self.bus.now_ns,
                             args=encode(args), kwargs={k:encode(v) for k,v in kwargs.items()},
                             result=encode(result), verdict_modified=False))
                self.instrumentation_wall_ns += time.perf_counter_ns()-began
            return result
        return invoke

    def emit(self, row):
        if not self.closed:
            self.log.write(json.dumps(plain(row), ensure_ascii=False, allow_nan=False)+'\n')

    def wire(self, seq, direction, message):
        stream = io.BytesIO()
        message.serialize(stream)
        path = self.output/('%05d_%s.bin' % (seq, direction))
        with path.open('xb') as out:
            out.write(stream.getvalue())
        return dict(reference(path), type=message._type, md5=message._md5sum,
                    bytes=stream.tell())

    def wrap(self, name, fn, wire=False):
        @wraps(fn)
        def invoke(*args, **kwargs):
            entered = time.perf_counter_ns()
            with self.lock:
                self.sequence += 1
                seq = self.sequence
                row = dict(sequence=seq, call=name, source_stamp_ns=self.bus.now_ns,
                           entered_performance_ns=time.perf_counter_ns(),
                           thread=threading.current_thread().name)
                if wire and not self.closed:
                    row['request'] = self.wire(seq, 'request', args[0])
                self.pending[seq] = dict(row)
                if wire:
                    self.emit(dict(row, event='begin'))
            start = time.perf_counter_ns()
            cpu = time.thread_time_ns()
            outcome = None
            result = None
            try:
                result = fn(*args, **kwargs)
                outcome = 'returned'
                return result
            except BaseException as exc:
                outcome = type(exc).__name__+': '+str(exc)
                raise
            finally:
                end = time.perf_counter_ns()
                row.update(event='end', wall_ns=end-start, thread_cpu_ns=time.thread_time_ns()-cpu,
                           outcome=outcome, source_end_ns=self.bus.now_ns)
                with self.lock:
                    self.pending.pop(seq, None)
                    self.samples.setdefault(name, []).append((row['wall_ns'], row['thread_cpu_ns']))
                    if not self.closed:
                        if wire and result is not None:
                            row['response'] = self.wire(seq, 'response', result)
                            for field in ('success', 'message', 'status', 'reason'):
                                if hasattr(result, field):
                                    row[field] = plain(getattr(result, field))
                        # Only slow geometry calls need individual rows; all
                        # calls contribute to the exact aggregate statistics.
                        if wire or row['wall_ns'] >= 20_000_000:
                            self.emit(row)
                    self.instrumentation_wall_ns += start-entered+time.perf_counter_ns()-end
        return invoke

    def progress(self):
        """Actual in-flight service calls; never a synthetic progress counter."""
        now=time.perf_counter_ns()
        # Diagnostics may be persisting a large lossless audit. A display
        # status read must not wait on that IO while the world needs feedback.
        if not self.lock.acquire(blocking=False):
            cached=getattr(self,'_progress_cache',dict(pending=[],completed={}))
            return dict(pending=[dict(r) for r in cached['pending']],
                completed=dict(cached['completed']),diagnostics_busy=True,
                snapshot_performance_ns=cached.get('snapshot_performance_ns'))
        try:
            row=dict(pending=[dict(call=r['call'],sequence=r['sequence'],
                elapsed_wall_sec=(now-r['entered_performance_ns'])/1e9)
                for r in self.pending.values() if r['call'].startswith('/supervisor/')],
                completed={k:len(v) for k,v in self.samples.items() if k.startswith('/supervisor/')},
                diagnostics_busy=False,snapshot_performance_ns=now)
            self._progress_cache=row
            return dict(row,pending=[dict(r) for r in row['pending']],completed=dict(row['completed']))
        finally:self.lock.release()

    def close(self):
        import numpy as np
        with self.lock:
            if self.closed:
                return
            self.closed = True
            summary = {}
            for name, values in self.samples.items():
                a = np.asarray(values, dtype=float)/1e9
                summary[name] = dict(calls=len(values), wall_sec=float(a[:, 0].sum()),
                                     thread_cpu_sec=float(a[:, 1].sum()),
                                     wall_p50_sec=float(np.percentile(a[:, 0], 50)),
                                     wall_p95_sec=float(np.percentile(a[:, 0], 95)),
                                     wall_max_sec=float(a[:, 0].max()))
            write_new(self.output/'results.json', dict(schema=1, completed_calls=summary,
                pending_at_snapshot=list(self.pending.values()),
                instrumentation_wall_sec=self.instrumentation_wall_ns/1e9,
                observation_support_calls=self.observation_support_count,
                observation_support_record_limit=256,
                observation_support_record_errors=getattr(self,'observation_support_record_errors',[]),
                observation_support_recording_complete=not getattr(self,'observation_support_record_errors',[]),
                timings_are_nested_not_additive=True, verdicts_modified=False,
                hardware_connected=False))
            self.log.close()
            if self.gate_context is not None:
                context, original = self.gate_context
                context['evaluate_explicit_candidate'] = original
            for owner, name, old in reversed(self.restore):
                setattr(owner, name, old)
            if self.observation_search_capture is not None:
                self.observation_search_capture.close()
            if self.registration_capture is not None:
                self.registration_capture.close()
