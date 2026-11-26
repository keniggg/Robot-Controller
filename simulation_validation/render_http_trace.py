"""Opt-in bounded HTTP phase evidence; never payloads, credentials or Store locks."""
from collections import deque
import json
import math
from pathlib import Path
import re
import threading
import time

MAX_EVENTS = 4096
MAX_TRACE_BYTES = 2 * 1024 * 1024
MAX_TAIL_EVENTS = 256
MAX_TAIL_BYTES = 256 * 1024
ROUTES = frozenset(('/session', '/register', '/scene', '/next', '/result', '/failure'))
OPERATIONS = frozenset(('next_job', 'body_read', 'body_parse', 'store_register',
                        'store_result', 'response_write'))
PHASES = frozenset(('route_entry', 'next_job_claimed', 'dispatch_exception', 'request_end')) | frozenset(
    operation + suffix for operation in OPERATIONS for suffix in ('_begin', '_end', '_exception'))
ERRORS = (TimeoutError, ConnectionError, ValueError, KeyError, TypeError, OSError, RuntimeError)
ERROR_NAMES = frozenset(kind.__name__ for kind in ERRORS) | {'OtherException'}
IDENTITY_FIELDS = frozenset(('session_id', 'run_id', 'scene_sha256', 'model_sha256',
    'state_sha256', 'frame_index', 'sequence', 'cycle', 'stamp_ns', 'epoch_ns', 'simulation_time_sec'))
DETAIL_FIELDS = frozenset(('exception_type', 'during_phase', 'declared_bytes', 'received_bytes'))
BASE_FIELDS = frozenset(('request_id', 'route', 'phase', 'monotonic_ns'))
MAX_PENDING_EVENTS = 8


def safe_identity(job):
    """Select only scalar fields from an already admitted broker job."""
    if type(job) is not dict:
        return {}
    result = {}
    for key, prefix in (('session_id', 'render-'), ('run_id', 'mujoco-')):
        value = job.get(key)
        if isinstance(value, str) and re.fullmatch(prefix + '[0-9a-f]{32}', value):
            result[key] = value
    for key in ('scene_sha256', 'model_sha256', 'state_sha256'):
        value = job.get(key)
        if isinstance(value, str) and re.fullmatch('[0-9a-f]{64}', value):
            result[key] = value
    for key in ('frame_index', 'sequence', 'cycle', 'stamp_ns', 'epoch_ns'):
        value = job.get(key)
        if type(value) is int and 0 <= value < 2**64:
            result[key] = value
    value = job.get('simulation_time_sec')
    if type(value) in (int, float) and 0 <= value <= 86400 and math.isfinite(value):
        result['simulation_time_sec'] = value
    return result


def exception_type(error):
    # Exception messages and arbitrary class names may contain private data.
    return next((kind.__name__ for kind in ERRORS if isinstance(error, kind)), 'OtherException')


def valid_details(fields):
    return (not set(fields) - DETAIL_FIELDS
        and ('exception_type' not in fields or (type(fields['exception_type']) is str
            and fields['exception_type'] in ERROR_NAMES))
        and ('during_phase' not in fields or (type(fields['during_phase']) is str
            and fields['during_phase'] in PHASES))
        and all(type(fields[key]) is int and 0 <= fields[key] <= 16 * 1024 * 1024
            for key in ('declared_bytes', 'received_bytes') if key in fields))


def valid_row(row):
    return (type(row) is dict and BASE_FIELDS <= set(row)
        and not set(row) - BASE_FIELDS - IDENTITY_FIELDS - DETAIL_FIELDS
        and type(row['request_id']) is int and 1 <= row['request_id'] < 2**64
        and type(row['route']) is str and row['route'] in ROUTES
        and type(row['phase']) is str and row['phase'] in PHASES
        and type(row['monotonic_ns']) is int and 0 <= row['monotonic_ns'] < 2**64
        and safe_identity(row) == {key: row[key] for key in IDENTITY_FIELDS if key in row}
        and valid_details({key: row[key] for key in DETAIL_FIELDS if key in row}))


class HttpPhaseTrace:
    def __init__(self, output, enabled=False, *, clock=time.monotonic_ns,
                 max_events=MAX_EVENTS, max_bytes=MAX_TRACE_BYTES,
                 max_tail_events=MAX_TAIL_EVENTS, max_tail_bytes=MAX_TAIL_BYTES):
        if type(enabled) is not bool:
            raise ValueError('http_phase_trace requires an explicit bool')
        if (type(max_events) is not int or not 1 <= max_events <= MAX_EVENTS
                or type(max_bytes) is not int or not 1 <= max_bytes <= MAX_TRACE_BYTES
                or type(max_tail_events) is not int or not 1 <= max_tail_events <= MAX_TAIL_EVENTS
                or type(max_tail_bytes) is not int or not 1 <= max_tail_bytes <= MAX_TAIL_BYTES):
            raise ValueError('bounded HTTP trace limits required')
        self.output = Path(output)
        self.enabled = enabled
        self.clock = clock
        self.max_events = max_events
        self.max_bytes = max_bytes
        self.max_tail_events = max_tail_events
        self.max_tail_bytes = max_tail_bytes
        self.lock = threading.Lock()
        self.events = self.bytes = self.requests = self.suppressed_empty_next = self.omitted = 0
        self.inflight = set()
        self.issues = set()
        self.stream = None
        self.closed = self.broken = False
        # Encoded immutable rows reuse the exact prefix allowlist. The ring is
        # independent of prefix capacity and never writes from a request path.
        self.tail = deque()
        self.tail_bytes = self.tail_seen = self.tail_evicted = self.tail_dropped = 0
        self.tail_snapshot_saved = False
        self.tail_snapshot_events = self.tail_snapshot_bytes = 0
        self.tail_issues = set()
        if enabled:
            try:
                self.stream = (self.output / 'http_phase_trace.jsonl').open('xb', buffering=0)
            except Exception:
                self.issues.add('open_failed')

    def write(self, rows):
        if not self.enabled:
            return
        if not self.lock.acquire(blocking=False):
            self.issues.add('trace_lock_busy')
            self.omitted += len(rows)
            self.tail_issues.add('trace_lock_busy')
            self.tail_dropped += len(rows)
            return
        try:
            if self.closed:
                self.issues.add('trace_unavailable')
                self.omitted += len(rows)
                self.tail_issues.add('trace_closed')
                self.tail_dropped += len(rows)
                return
            for row in rows:
                if not valid_row(row):
                    self.issues.add('trace_row_rejected')
                    self.omitted += 1
                    self.tail_issues.add('trace_row_rejected')
                    self.tail_dropped += 1
                    continue
                try:
                    raw = (json.dumps(row, separators=(',', ':'), allow_nan=False) + '\n').encode()
                except Exception:
                    self.issues.add('trace_encoding_failed')
                    self.omitted += 1
                    self.tail_issues.add('trace_encoding_failed')
                    self.tail_dropped += 1
                    continue
                self.tail_seen += 1
                try:
                    if len(raw) > self.max_tail_bytes:
                        self.tail_issues.add('tail_row_exceeds_byte_cap')
                        self.tail_dropped += 1
                    else:
                        while self.tail and (len(self.tail) >= self.max_tail_events
                                or self.tail_bytes + len(raw) > self.max_tail_bytes):
                            self.tail_bytes -= len(self.tail.popleft())
                            self.tail_evicted += 1
                        self.tail.append(raw)
                        self.tail_bytes += len(raw)
                except Exception:
                    self.issues.add('tail_buffer_failed')
                    self.tail_issues.add('tail_buffer_failed')
                    self.tail_dropped += 1
                # Prefix I/O failure or capacity does not disable the purely
                # in-memory diagnostic suffix. Existing prefix omissions and
                # complete=false evidence remain visible independently.
                if self.broken or self.stream is None:
                    self.issues.add('trace_unavailable')
                    self.omitted += 1
                    continue
                if self.events >= self.max_events or self.bytes + len(raw) > self.max_bytes:
                    self.issues.add('trace_cap')
                    self.omitted += 1
                    continue
                # Small bounded writes, no per-event fsync and no Store lock.
                try:
                    count = self.stream.write(raw)
                    if type(count) is int and 0 <= count <= len(raw):
                        self.bytes += count
                    if count != len(raw):
                        raise OSError('short trace write')
                except Exception:
                    self.issues.add('write_failed')
                    self.broken = True
                    self.omitted += 1
                    continue
                self.events += 1
        finally:
            self.lock.release()

    def request(self, route, current=None):
        if not self.enabled or type(route) is not str or route not in ROUTES:
            return None
        if not self.lock.acquire(blocking=False):
            self.issues.add('admission_lock_busy')
            self.omitted += 1
            self.tail_issues.add('admission_lock_busy')
            self.tail_dropped += 1
            return None
        try:
            if self.closed:
                self.issues.add('request_after_close')
                self.omitted += 1
                self.tail_issues.add('request_after_close')
                self.tail_dropped += 1
                return None
            self.requests += 1
            request_id = self.requests
            self.inflight.add(request_id)
        finally:
            self.lock.release()
        job = current[1] if isinstance(current, tuple) and len(current) == 2 else None
        try:
            return RequestTrace(self, request_id, route, safe_identity(job))
        except Exception:
            self.issues.add('request_trace_failed')
            self.tail_issues.add('request_trace_failed')
            self.tail_dropped += 1
            self.finish(request_id)
            return None

    def finish(self, request_id):
        if not self.lock.acquire(blocking=False):
            # Leave the request in flight so final completeness cannot be true.
            self.issues.add('finish_lock_busy')
            self.tail_issues.add('finish_lock_busy')
            return
        try:
            self.inflight.discard(request_id)
        finally:
            self.lock.release()

    def summary(self):
        return dict(enabled=self.enabled,
            complete=self.enabled and not self.issues and not self.omitted and not self.inflight,
            coverage='authenticated known routes admitted before close; empty /next polling intentionally suppressed',
            events=self.events, bytes=self.bytes, max_events=self.max_events, max_bytes=self.max_bytes,
            requests=self.requests, active_requests=len(self.inflight),
            suppressed_empty_next=self.suppressed_empty_next, omitted_events=self.omitted,
            issues=sorted(self.issues), payloads_headers_credentials_recorded=False, per_event_fsync=False,
            tail=dict(coverage='bounded suffix of admitted sanitized phase events; not a complete session',
                full_session_coverage=False,
                identity_source='claimed /next job or route-entry current-job snapshot; never parsed request payload',
                max_events=self.max_tail_events, max_bytes=self.max_tail_bytes,
                retained_events=len(self.tail), retained_bytes=self.tail_bytes,
                seen_valid_events=self.tail_seen, evicted_events=self.tail_evicted,
                dropped_events=self.tail_dropped, issues=sorted(self.tail_issues),
                snapshot_saved=self.tail_snapshot_saved,
                snapshot_events=self.tail_snapshot_events, snapshot_bytes=self.tail_snapshot_bytes,
                active_requests=len(self.inflight), per_event_io=False))

    def close(self):
        if not self.enabled:
            return None
        self.closed = True
        tail_snapshot = None
        if not self.lock.acquire(blocking=False):
            self.issues.add('close_lock_busy')
            self.tail_issues.add('close_lock_busy')
        else:
            try:
                if self.inflight:
                    self.issues.add('active_requests_at_close')
                    self.tail_issues.add('active_requests_at_close')
                tail_snapshot = tuple(self.tail)
                if self.stream is not None:
                    try:
                        self.stream.close()
                    except Exception:
                        self.issues.add('close_failed')
            finally:
                self.lock.release()
        # A normal close writes the bounded snapshot independently of prefix
        # success. Never wait for a logger/Store lock or fsync for this evidence.
        if tail_snapshot is not None:
            try:
                raw = b''.join(tail_snapshot)
                with (self.output / 'http_phase_trace_tail.jsonl').open('xb') as stream:
                    if stream.write(raw) != len(raw):
                        raise OSError('short trace tail write')
                self.tail_snapshot_saved = True
                self.tail_snapshot_events = len(tail_snapshot)
                self.tail_snapshot_bytes = len(raw)
            except Exception:
                self.issues.add('tail_write_failed')
                self.tail_issues.add('tail_write_failed')
        result = self.summary()
        try:
            with (self.output / 'http_phase_trace_status.json').open('xb') as stream:
                raw = (json.dumps(result, sort_keys=True) + '\n').encode()
                if stream.write(raw) != len(raw):
                    raise OSError('short trace status write')
        except Exception:
            self.issues.add('status_write_failed')
            result = self.summary()
        return result


class RequestTrace:
    def __init__(self, owner, request_id, route, job):
        self.owner, self.request_id, self.route, self.job = owner, request_id, route, job
        self.buffer = [] if route == '/next' else None
        self.suppressed = self.ended = False
        self.phase = 'route_entry'
        self.event('route_entry')

    def event(self, phase, **fields):
        if self.suppressed:
            return
        # Reject unexpected fields so callers cannot dump a body, header or
        # exception message by mistake.
        if type(phase) is not str or phase not in PHASES or not valid_details(fields):
            self.owner.issues.add('trace_field_rejected')
            self.owner.tail_issues.add('trace_field_rejected')
            self.owner.tail_dropped += 1
            return
        try:
            now = self.owner.clock()
            if type(now) is not int or not 0 <= now < 2**64:
                raise ValueError('bounded monotonic clock required')
        except Exception:
            self.owner.issues.add('clock_failed')
            self.owner.tail_issues.add('clock_failed')
            self.owner.tail_dropped += 1
            return
        row = dict(request_id=self.request_id, route=self.route, phase=phase,
                   monotonic_ns=now, **self.job, **fields)
        self.phase = phase
        if self.buffer is not None:
            if len(self.buffer) >= MAX_PENDING_EVENTS:
                self.owner.issues.add('pending_trace_cap')
                self.owner.omitted += 1
                self.owner.tail_issues.add('pending_trace_cap')
                self.owner.tail_dropped += 1
            else:
                self.buffer.append(row)
        else:
            self.owner.write([row])

    def activate(self):
        if self.buffer is not None:
            rows, self.buffer = self.buffer, None
            for row in rows:
                row.update(self.job)
            self.owner.write(rows)

    def next_result(self, value):
        if value is None:
            self.buffer = None
            self.suppressed = True
            self.owner.suppressed_empty_next += 1
        else:
            if type(value) is dict and type(value.get('job')) is dict:
                self.job = safe_identity(value['job'])
                self.activate()
                self.event('next_job_claimed')
            else:
                self.activate()

    def call(self, operation, callback, **fields):
        if type(operation) is not str or operation not in OPERATIONS:
            self.owner.issues.add('trace_operation_rejected')
            return callback()
        self.event(operation + '_begin', **fields)
        try:
            value = callback()
        except BaseException as error:
            self.activate()
            self.event(operation + '_exception', exception_type=exception_type(error))
            raise
        end_fields = dict(fields)
        if operation == 'body_read' and type(value) is bytes:
            end_fields['received_bytes'] = len(value)
        self.event(operation + '_end', **end_fields)
        return value

    def exception(self, error):
        during = self.phase
        self.activate()
        self.event('dispatch_exception', during_phase=during, exception_type=exception_type(error))

    def finish(self):
        if self.ended:
            return
        self.ended = True
        if self.buffer is not None:
            self.activate()
        self.event('request_end')
        self.owner.finish(self.request_id)


def traced_call(trace, operation, callback, **fields):
    return callback() if trace is None else trace.call(operation, callback, **fields)
