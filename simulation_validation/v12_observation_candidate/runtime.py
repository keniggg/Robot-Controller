"""Observation hooks for the separate review patch. No simulator or launcher imports."""
import hashlib
import json
import math
import os
from pathlib import Path
from threading import Lock
import time

from .evidence import EventBuffer, FRAME, SECOND, load_seal, evaluate, seal

FILES = {role: 'v12_' + role + '_observations.json' for role in
         ('host', 'owner', 'consumer', 'broker')}
OWNERS = {}
FRESH = 6 * SECOND


def _clock():
    # Linux CLOCK_MONOTONIC, not graph/source time. Compare boot and time namespace.
    try:
        boot = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        namespace = os.readlink('/proc/self/ns/time')
        return {'clock': 'CLOCK_MONOTONIC', 'boot_id': boot, 'time_namespace': namespace}
    except OSError:
        return None


def _read(path, *, first_line=False):
    with Path(path).open('rb') as f:
        blob = f.readline(1_048_577) if first_line else f.read(1_048_577)
    if len(blob) > 1_048_576:
        raise ValueError('oversized observation input')
    return json.loads(blob), hashlib.sha256(blob).hexdigest()


def _reason(exc):
    return type(exc).__name__ + ': ' + str(exc) if isinstance(exc, BaseException) else str(exc)


def _safe(method):
    def wrapped(self, *args, **kwargs):
        try:
            return method(self, *args, **kwargs)
        except Exception:
            self.buffer.invalid += 1
            return None
    return wrapped


class Disabled:
    def __getattr__(self, _):
        return self._skip

    @staticmethod
    def _skip(*args, **kwargs):
        pass


class Collector:
    def __init__(self, output, session_id, run_id, role, capacity):
        self.output = Path(output)
        self.session_id = session_id
        self.run_id = run_id
        self.role = role
        self.buffer = EventBuffer(capacity, clock=_clock())
        self.sealed = False

    def emit(self, event, ns=None, *, cycle=0, **fields):
        if self.sealed:
            return False
        return self.buffer.record(event, time.monotonic_ns() if ns is None else ns,
                                  session_id=self.session_id, run_id=self.run_id,
                                  cycle=cycle, **fields)

    def frame(self, event, row, ns=None, **extra):
        row = row or {}
        if (row.get('session_id', self.session_id) != self.session_id
                or row.get('run_id', self.run_id) != self.run_id):
            self.buffer.invalid += 1
            return
        keys = FRAME[3:] + ('model_sha256', 'scene_sha256')
        fields = {k: row[k] for k in keys if k in row}
        self.emit(event, ns, cycle=row.get('cycle', 0), **fields, **extra)

    @_safe
    def seal(self):
        if self.sealed:
            return
        self.sealed = True
        seal(self.buffer, self.output / FILES[self.role], role=self.role)


def _fresh(row, sid, now):
    stamp = row.get('received_monotonic_ns')
    return (row.get('status') == 'ready' and row.get('session_id') == sid
            and bool(row.get('worker_id')) and type(stamp) is int and 0 <= now-stamp < FRESH)


class Owner(Collector):
    def __init__(self, output, session, gpu_session_path, hz, dt, sim_sec, run_id):
        if not all(math.isfinite(x) and x > 0 for x in (hz, dt, sim_sec)):
            raise ValueError('invalid frozen sampling schedule')
        self.max_slots = math.ceil(hz * sim_sec) + 2
        super().__init__(output, session['session_id'], run_id, 'owner',
                         min(100_000, self.max_slots * 6 + 24))
        self.gpu_path = Path(gpu_session_path) if gpu_session_path else None
        self.hz = hz
        self.last_slot = 0
        self.last_step = 0
        self.last_source = 0.
        self.latest = []
        self.finished = None
        self.waiting = {}

    @_safe
    def ready(self, release, graph, camera):
        # One startup observation only; nothing here waits, dispatches or gates.
        out = self.output
        candidate_checks = {}
        def check(name, read):
            try:
                candidate_checks[name] = read()
            except (OSError, ValueError, TypeError, KeyError, AttributeError):
                candidate_checks[name] = (False, {})
        def graph_record():
            row, digest = _read(graph.output / 'startup_readiness.json')
            cfg, config_hash = _read(out/'production_graph/configuration_criteria.json')
            return row.get('ready') is True and cfg.get('run_id') == self.run_id, {
                'reference_sha256': digest, 'graph_config_sha256': config_hash}
        bootstrap, _ = _read(out/'render_channel/000000/consumed.json')
        def recording():
            cfg, digest = _read(out/'sensor_process/configuration.json')
            live, runtime_sha = _read(out/'sensor_process/runtime.json')
            first, stream_sha = _read(out/'public_sensor_stream/frames.jsonl', first_line=True)
            packet, packet_sha = _read(out/'public_sensor_stream/frame_000000/sensor.json')
            ok = (cfg.get('record_sensor_stream') is True and cfg.get('sample_hz') == self.hz
                  and type(live.get('pid')) is int and live['pid'] > 0 and live.get('physical_steps') == 0
                  and first.get('frame_index') == 0 and first.get('rejection') is None
                  and first.get('packet', {}).get('sha256') == packet_sha
                  and packet.get('stamp_ns') == bootstrap.get('stamp_ns')
                  and packet.get('run_id') == self.run_id and camera.packet is not None)
            fields = dict(reference_sha256=digest, runtime_sha256=runtime_sha,
                          stream_sha256=stream_sha, bootstrap_stamp_ns=packet.get('stamp_ns'))
            if cfg.get('sensor_fault'):
                derived, deriv_sha = _read(out/'derived_sensor_stream/frames.jsonl', first_line=True)
                derived_packet, deriv_packet_sha = _read(out/'derived_sensor_stream/frame_000000/sensor.json')
                ok = ok and (derived.get('frame_index') == 0 and derived.get('rejection') is None
                     and derived.get('packet', {}).get('sha256') == deriv_packet_sha
                     and derived_packet.get('stamp_ns') == packet.get('stamp_ns')
                     and derived_packet.get('run_id') == self.run_id)
                fields['derived_stream_sha256'] = deriv_sha
            return ok, fields
        def cuda():
            from_session, _ = _read(self.gpu_path)
            local, digest = _read(out/'gpu_worker_status.json')
            bound, bound_sha = _read(out/'gpu_channel_events.jsonl', first_line=True)
            now = time.monotonic_ns()
            sid = from_session['session_id']
            return (_fresh(local, sid, now) and local.get('expected_runtime') == from_session['expected_runtime']
                    and bound.get('event') == 'channel_bound' and bound.get('session_id') == sid
                    and bound.get('run_id') == self.run_id), dict(
                reference_sha256=digest, binding_sha256=bound_sha, gpu_session_id=sid,
                worker_id=local.get('worker_id'), received_ns=local.get('received_monotonic_ns'))
        def render():
            row, digest = _read(out/'render_channel/worker_status.json')
            binding, binding_sha = _read(out/'render_channel/binding.json')
            return (_fresh(row, self.session_id, time.monotonic_ns())
                    and row.get('worker_id') == bootstrap.get('worker_id')
                    and bootstrap.get('run_id') == binding.get('run_id') == self.run_id
                    and bootstrap.get('session_id') == binding.get('session_id') == self.session_id
                    and bootstrap.get('frame_index') == 0 and bootstrap.get('simulation_time_sec') == 0.
                    and bootstrap.get('scene_sha256') == binding.get('scene_sha256')
                    and bootstrap.get('model_sha256') == binding['manifest'].get('model_sha256')), {
                'reference_sha256': digest, 'binding_sha256': binding_sha,
                'worker_id': row.get('worker_id'), 'received_ns': row.get('received_monotonic_ns'),
                'bootstrap_stamp_ns': bootstrap.get('stamp_ns')}
        for name, hypothesis in (('graph', graph_record), ('recording', recording),
                                 ('cuda', cuda), ('r5', render)):
            check(name, hypothesis)
        check('release', lambda: (
            release.get('run_id') == self.run_id
            and type(release.get('deadline_monotonic_ns')) is int
            and release['deadline_monotonic_ns'] > time.monotonic_ns(),
            {'release_deadline_ns': release.get('deadline_monotonic_ns')}))
        now = time.monotonic_ns()
        for name, (ok, details) in candidate_checks.items():
            if name in ('cuda', 'r5'):
                tick = details.get('received_ns')
                ok = ok and type(tick) is int and 0 <= now-tick < FRESH
            candidate_checks[name] = (ok, details)
            self.emit('ready_check', now, component=name, ok=bool(ok), **details)
        # Evaluate also checks all snapshot records (including ages and host registration).
        if all(ok for ok, _ in candidate_checks.values()):
            self.emit('ready', now)

    @_safe
    def step(self, total_steps, source_sec, cycle):
        if (not math.isfinite(source_sec) or total_steps != self.last_step + 1
                or source_sec <= self.last_source):
            self.buffer.invalid += 1
            return
        self.last_step, self.last_source = total_steps, source_sec
        if total_steps != 1 and source_sec + 1e-12 < (self.last_slot + 1) / self.hz:
            return
        now, source = time.monotonic_ns(), round(source_sec * SECOND)
        self.emit('step', now, cycle=cycle, step=total_steps, source_ns=source)
        if self.latest:
            # Reaching another real step proves the previous crossing was not published
            # if a diagnostic bind is absent; only claim a reason backed by hook evidence.
            for due in self.latest:
                slot = due[0]
                if slot in self.waiting and self.waiting[slot][0]:
                    self.mark_unpublished(due, 'prior_frame_blocked')
                self.waiting.pop(slot, None)
            self.latest.clear()
        # Match production's due tolerance. Do not perform acquisition or advance time.
        while source_sec + 1e-12 >= (self.last_slot + 1) / self.hz:
            if self.last_slot == self.max_slots:
                self.buffer.overflow += 1
                break
            self.last_slot += 1
            item = (self.last_slot, total_steps, source, cycle)
            self.latest.append(item)
            self.emit('due', now, cycle=cycle, slot_index=self.last_slot,
                      step=total_steps, source_ns=source)

    def current(self, cycle, source_sec):
        if not self.latest:
            return ()
        return tuple(x for x in self.latest
                     if x[2] == round(source_sec * SECOND) and x[3] == cycle)

    def mark_unpublished(self, due, reason):
        slot, _, _, cycle = due
        self.emit('unpublished', cycle=cycle, slot_index=slot, reason=reason)

    @_safe
    def observe_due(self, cycle, source_sec, pending):
        for due in self.current(cycle, source_sec):
            self.waiting.setdefault(due[0], (bool(pending),))

    @_safe
    def bind(self, record):
        if record['frame_index'] == 0:
            return
        due = self.current(record['cycle'], record['simulation_time_sec'])
        if not due:
            self.buffer.invalid += 1
            return
        slot, step, _, _ = due[0]
        self.frame('bind', record, slot_index=slot, step=step)
        for d in due[1:]:
            self.mark_unpublished(d, 'crossed_multiple_source_slots_single_original_capture')
        for d in due:
            self.latest.remove(d)
            self.waiting.pop(d[0], None)

    @_safe
    def unpublished(self, cycle, source_sec, reason):
        for due in self.current(cycle, source_sec):
            waiting = self.waiting.pop(due[0], (False,))
            self.mark_unpublished(due, ('prior_frame_blocked: ' if waiting[0] else '') + _reason(reason))
            self.latest.remove(due)

    @_safe
    def capture_failed(self, row, exc):
        self.frame('owner_capture_failed', row, reason=_reason(exc))

    @_safe
    def finish(self, total_steps, source_sec, cycle, termination):
        self.finished = (cycle, _reason(termination))
        self.emit('end', cycle=cycle, last_slot=self.last_slot, step=total_steps,
                  source_ns=round(source_sec * SECOND), reason=_reason(termination))

    @_safe
    def seal(self):
        if self.sealed:
            return
        if self.finished and self.finished[1] != 'completed':
            for due in self.latest:
                slot = due[0]
                waiting = self.waiting.pop(slot, (False,))
                self.mark_unpublished(due, ('prior_frame_blocked: ' if waiting[0] else 'source_stopped: ')
                                      + self.finished[1])
        super().seal()
        OWNERS.pop(self.output, None)


class Consumer(Collector):
    @_safe
    def state_ready(self, now, job):
        self.frame('state_ready', job, now, capture_ns=job.get('created_monotonic_ns'),
                   deadline_ns=job.get('deadline_monotonic_ns'), epoch_ns=job.get('epoch_ns'),
                   simulation_time_ns=(round(job['simulation_time_sec'] * SECOND)
                                       if 'simulation_time_sec' in job else None))

    @_safe
    def published(self, job):
        self.frame('published', job)

    @_safe
    def validated(self, received, job, reply):
        self.frame('validated', job, received, pixels_sha256=reply.get('pixels_sha256'))

    @_safe
    def failed(self, job, exc):
        if job is None:
            self.emit('broker_error', reason=_reason(exc))
        else:
            self.frame('failed', job, reason=_reason(exc))


class Broker(Collector):
    def __init__(self, *args):
        super().__init__(*args)
        self.record_guard = Lock()

    def emit(self, *args, **kwargs):
        # Handler errors can arrive in different threads. Diagnostics must never
        # wait on another record or on sealing.
        if not self.record_guard.acquire(blocking=False):
            self.buffer.invalid += 1
            return False
        try:
            return super().emit(*args, **kwargs)
        finally:
            self.record_guard.release()

    @_safe
    def seal(self):
        with self.record_guard:
            # Detach from the hot path first; original handler never waits on this.
            if self.sealed:
                return
            self.sealed = True
        seal(self.buffer, self.output / FILES[self.role], role=self.role)

    @_safe
    def returned(self, value, receive_ns):
        if not isinstance(value, dict) or value.get('session_id') != self.session_id:
            self.invalid('/result', receive_ns, 'foreign_or_malformed_result')
            return
        if self.run_id is None and isinstance(value.get('run_id'), str):
            self.run_id = value['run_id']
        self.frame('returned', value, receive_ns, pixels_sha256=value.get('pixels_sha256'))

    @_safe
    def ack(self, value, ack_ns):
        if self.run_id is None and isinstance(value.get('run_id'), str):
            self.run_id = value['run_id']
        self.frame('ack', value, ack_ns)

    @_safe
    def invalid(self, route, receive_ns, exc):
        if route == '/result':
            self.emit('broker_error', receive_ns, reason=_reason(exc))


class Host(Collector):
    @_safe
    def snapshot(self, render_path, gpu_path, launch_ns):
        self.emit('launch', launch_ns)
        try:
            gpu_session, _ = _read(gpu_path)
            gpu_root = Path(gpu_path).parent
            register, reg_sha = _read(gpu_root/'broker/worker_registration.json')
            qualification, qualification_sha = _read(gpu_root/'registration_dispatch/results.json')
            upstream_path = gpu_root/'experiments/historical_roundtrip/physics/results.json'
            upstream, upstream_sha = _read(upstream_path)
            said = qualification['qualifier']
            # The existing activation permits exactly one registered worker.
            ok = (register.get('session_id') == gpu_session['session_id']
                  and bool(register.get('worker_id')) and register.get('runtime') == gpu_session['expected_runtime']
                  and register.get('network_all_cuda') is True and register.get('cpu_fallback') is False
                  and register.get('health', {}).get('loaded') is True
                  and register.get('health', {}).get('protocol_version') == 3
                  and qualification.get('status') == 'ROUNDTRIP_PASSED'
                  and qualification.get('physical_steps') == 0 and qualification.get('returncode') == 0
                  and Path(said['path']) == upstream_path and said['sha256'] == upstream_sha
                  and upstream.get('original_protocol_validator_used') is True
                  and upstream.get('status') == 'ORIGINAL_CLIENT_REAL_CUDA_ROUNDTRIP_PASSED')
            self.emit('preflight_check', component='cuda', ok=bool(ok),
                      gpu_session_id=gpu_session['session_id'], worker_id=register.get('worker_id'),
                      reference_sha256=reg_sha, qualification_sha256=qualification_sha)
        except (OSError, ValueError, TypeError, KeyError):
            self.emit('preflight_check', component='cuda', ok=False)
        try:
            render_session, _ = _read(render_path)
            render_root = Path(render_path).parent
            register, reg_sha = _read(render_root/'broker/worker_registration.json')
            renderer = register['renderer']
            ok = (register.get('session_id') == self.session_id and 'transport_policy' not in render_session
                  and register.get('files') == render_session['worker_files']
                  and bool(register.get('worker_id')) and renderer.get('platform') == 'win32'
                  and renderer.get('mujoco_version') == '3.2.3'
                  and 'RTX 4070' in renderer.get('gl_renderer', '')
                  and renderer.get('physical_steps') == 0 and renderer.get('blocked_step_attempts') == 0
                  and renderer.get('cpu_fallback') is False)
            self.emit('preflight_check', component='r5', ok=bool(ok),
                      worker_id=register.get('worker_id'), reference_sha256=reg_sha)
        except (OSError, ValueError, TypeError, KeyError):
            self.emit('preflight_check', component='r5', ok=False)


def _enabled(session):
    return (session.get('purpose') == 'complete_closure_task' and 'transport_policy' not in session
            and type(session.get('max_frames')) is int and 0 < session['max_frames'] <= 6000)


def owner(output, render_session, gpu_session, sample_hz, dt, round_sim_sec, run_id):
    try:
        session, _ = _read(render_session)
        if not _enabled(session):
            return Disabled()
        result = Owner(output, session, gpu_session, sample_hz, dt, round_sim_sec, run_id)
        OWNERS[Path(output)] = result
        return result
    except Exception:
        return Disabled()


def preflight(output, render_session, gpu_session, run_id, launch_ns=None):
    try:
        session, _ = _read(render_session)
        if not _enabled(session):
            return Disabled()
        result = Host(output, session['session_id'], run_id, 'host', 8)
        result.snapshot(Path(render_session), Path(gpu_session), launch_ns)
        return result
    except Exception:
        return Disabled()


def consumer(output, session, run_id):
    try:
        if _enabled(session):
            result = Consumer(output, session['session_id'], run_id, 'consumer', session['max_frames'] * 4 + 8)
            # Best-effort fallback on the original process's startup failure/normal exit.
            import atexit
            atexit.register(result.seal)
            return result
    except Exception:
        pass
    return Disabled()


def broker(output, session):
    try:
        if _enabled(session):
            return Broker(output, session['session_id'], None, 'broker', session['max_frames'] * 4 + 16)
    except Exception:
        pass
    return Disabled()


def _call(output, method, *args):
    try:
        obs = OWNERS.get(Path(output))
        if obs:
            getattr(obs, method)(*args)
    except Exception:
        if obs:
            obs.buffer.invalid += 1


def pipeline_due(output, cycle, sim_sec, pending):
    _call(output, 'observe_due', cycle, sim_sec, pending)


def pipeline_bind(output, record):
    _call(output, 'bind', record)


def pipeline_unpublished(output, cycle, sim_sec, reason):
    _call(output, 'unpublished', cycle, sim_sec, reason)


def pipeline_failure(output, record, exc):
    _call(output, 'capture_failed', record, exc)


def read_round(output, render_broker_output):
    """Join sealed candidate evidence only; no service or simulator access."""
    dirs = {'host': Path(output), 'owner': Path(output)/'physics',
            'consumer': Path(output)/'physics', 'broker': Path(render_broker_output)}
    def missing(result, finding):
        result['evidence_gaps'].append(finding)
        result['issues'].append(finding)
        if result['status'] != 'failed':
            result['status'] = 'insufficient_evidence'
        return result
    buffers, absent = {}, []
    for role, path in dirs.items():
        try:
            buffers[role] = load_seal(path/FILES[role], role)
        except (OSError, ValueError, KeyError, TypeError):
            absent.append(role)
    result = evaluate(*buffers.values())
    for role in absent:
        missing(result, 'missing_or_invalid_seal:' + role)
    if any(not b.clock for b in buffers.values()) or len({str(b.clock) for b in buffers.values()}) != 1:
        missing(result, 'ubuntu_monotonic_clock_scope_not_proven')
        result['t0_ns'] = None
    if 'host' in buffers and 'owner' in buffers:
        host = buffers['host'].records
        owner_rows = buffers['owner'].records
        ready_rows = [r for r in owner_rows if r['kind'] == 'ready']
        for which in ('cuda', 'r5'):
            earlier = [r for r in host if r['kind'] == 'preflight_check' and r.get('component') == which]
            local = [r for r in owner_rows if r['kind'] == 'ready_check' and r.get('component') == which]
            if (len(earlier) != 1 or len(local) != 1 or len(ready_rows) != 1
                    or not (earlier[0].get('ok') and local[0].get('ok'))
                    or not earlier[0]['mono_ns'] <= local[0]['mono_ns'] <= ready_rows[0]['mono_ns']
                    or earlier[0].get('worker_id') != local[0].get('worker_id')
                    or earlier[0].get('gpu_session_id') != local[0].get('gpu_session_id')):
                missing(result, 'readiness_identity_not_proven:' + which)
                result['t0_ns'] = None
    else:
        result['t0_ns'] = None
    if result['t0_ns'] is None:
        result.update(anchor_frame=None, window_end_ns=None, ready_to_anchor_ns=None,
                      delivery_frames=[], latency_samples=[], delivery_bins=[0]*6,
                      maximum_delivery_gap_ns=None)
    return result
