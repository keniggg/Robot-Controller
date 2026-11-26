"""In-memory HTTP/fault evidence only: no live socket, GPU, physics or task acceptance."""
import io
import json
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

from . import render_broker as broker
from .gpu_wire import dumps
from .render_http_trace import (HttpPhaseTrace, MAX_PENDING_EVENTS, MAX_TAIL_EVENTS,
                               MAX_TAIL_BYTES, safe_identity, traced_call)

SECRET = 'fixture-private-header-body-and-exception-never-record-this'


def job():
    return dict(session_id='render-' + '1' * 32, run_id='mujoco-' + '2' * 32,
        scene_sha256='3' * 64, model_sha256='4' * 64, state_sha256='5' * 64,
        frame_index=39, sequence=66, cycle=0, stamp_ns=1234567, epoch_ns=1200000,
        simulation_time_sec=2.6, pixels_b64=SECRET, bearer_token=SECRET)


def records(output):
    return [json.loads(line) for line in (output / 'http_phase_trace.jsonl').read_text().splitlines()]


def tail_records(output):
    return [json.loads(line) for line in (output / 'http_phase_trace_tail.jsonl').read_text().splitlines()]


def test_default_is_inert_even_with_nonexistent_output(tmp_path):
    out = tmp_path / 'not-created'
    trace = HttpPhaseTrace(out)
    assert trace.request('/result', ('path', job())) is None
    assert traced_call(None, 'store_result', lambda: 17) == 17
    assert trace.close() is None and not out.exists()
    assert not trace.summary()['enabled'] and not trace.summary()['complete']


@pytest.mark.parametrize('field,value', [('enabled', 1), ('max_events', True),
    ('max_events', 0), ('max_events', 4097), ('max_bytes', 0), ('max_bytes', 2**22),
    ('max_tail_events', True), ('max_tail_events', 0), ('max_tail_events', 257),
    ('max_tail_bytes', True), ('max_tail_bytes', 0), ('max_tail_bytes', 256*1024+1)])
def test_limits_are_explicit_and_bounded(tmp_path, field, value):
    with pytest.raises(ValueError): HttpPhaseTrace(tmp_path, **{field: value})


def test_identity_is_only_validated_scalar_metadata():
    value = job()
    assert safe_identity(value) == {key: item for key, item in value.items()
        if key not in {'pixels_b64', 'bearer_token'}}
    value.update(frame_index=True, stamp_ns=-1, simulation_time_sec=10**1000,
                 state_sha256=SECRET, run_id=SECRET)
    clean = safe_identity(value)
    assert not {'frame_index', 'stamp_ns', 'simulation_time_sec', 'state_sha256', 'run_id'} & set(clean)


@pytest.mark.parametrize('cap', ['events', 'bytes'])
def test_cap_is_never_reported_as_complete(tmp_path, cap):
    trace = HttpPhaseTrace(tmp_path, True, max_events=2 if cap == 'events' else 4096,
                           max_bytes=180 if cap == 'bytes' else 2 * 1024 * 1024)
    r = trace.request('/result', ('path', job()))
    for _ in range(20): traced_call(r, 'store_result', lambda: 23)
    r.finish()
    status = trace.close()
    assert not status['complete'] and 'trace_cap' in status['issues']
    assert status['omitted_events'] and status['events'] <= status['max_events']
    assert (tmp_path / 'http_phase_trace.jsonl').stat().st_size <= status['max_bytes']
    assert status['tail']['snapshot_saved'] and tail_records(tmp_path)
    assert status['tail']['full_session_coverage'] is False


def test_empty_poll_is_suppressed_but_claim_retains_all_phases(tmp_path):
    trace = HttpPhaseTrace(tmp_path, True)
    for _ in range(20):
        r = trace.request('/next')
        value = traced_call(r, 'next_job', lambda: None)
        r.next_result(value)
        traced_call(r, 'response_write', lambda: 1)
        r.finish()
    assert records(tmp_path) == []
    r = trace.request('/next')
    value = traced_call(r, 'next_job', lambda: dict(job=job(), binding={'private': SECRET}))
    r.next_result(value)
    traced_call(r, 'response_write', lambda: 1)
    r.finish()
    status = trace.close()
    rows = records(tmp_path)
    assert status['complete'] and status['suppressed_empty_next'] == 20
    assert [v['phase'] for v in rows] == ['route_entry', 'next_job_begin', 'next_job_end',
        'next_job_claimed', 'response_write_begin', 'response_write_end', 'request_end']
    assert all(v['frame_index'] == 39 and v['state_sha256'] == '5' * 64 for v in rows)
    assert tail_records(tmp_path) == rows
    assert SECRET not in (tmp_path / 'http_phase_trace.jsonl').read_text()


def test_logger_lock_does_not_block_original_callback_or_close(tmp_path):
    trace = HttpPhaseTrace(tmp_path, True)
    r = trace.request('/result', ('path', job()))
    trace.lock.acquire()
    result = []
    thread = threading.Thread(target=lambda: result.append(traced_call(r, 'store_result', lambda: 42)))
    thread.start(); thread.join(1)
    assert not thread.is_alive() and result == [42]
    # Closing while the logger lock is held must also return without waiting.
    status = trace.close()
    assert not status['complete'] and 'close_lock_busy' in status['issues']
    assert status['tail']['snapshot_saved'] is False
    assert status['tail']['dropped_events'] >= 2
    assert {'trace_lock_busy', 'close_lock_busy'} <= set(status['tail']['issues'])
    assert not (tmp_path / 'http_phase_trace_tail.jsonl').exists()
    trace.lock.release()
    r.finish()
    trace.stream.close()


def test_admission_and_finish_lock_busy_cannot_claim_complete(tmp_path):
    trace = HttpPhaseTrace(tmp_path, True)
    trace.lock.acquire()
    assert trace.request('/result') is None
    trace.lock.release()
    r = trace.request('/result')
    trace.lock.acquire(); r.finish(); trace.lock.release()
    status = trace.close()
    assert not status['complete'] and status['active_requests'] == 1
    assert {'admission_lock_busy', 'finish_lock_busy'} <= set(status['issues'])


@pytest.mark.parametrize('failure', ['open', 'write', 'short_write', 'clock', 'close'])
def test_trace_failure_never_replaces_callback_result_or_exception(tmp_path, failure):
    output = tmp_path / 'missing' if failure == 'open' else tmp_path
    def clock():
        if failure == 'clock': raise OSError(SECRET)
        return time.monotonic_ns()
    trace = HttpPhaseTrace(output, True, clock=clock)
    stream = trace.stream
    if failure in ('write', 'short_write', 'close'):
        class Faulty:
            def write(self, raw):
                if failure == 'write': raise OSError(SECRET)
                if failure == 'short_write': return stream.write(raw[:4])
                return stream.write(raw)
            def close(self):
                stream.close()
                if failure == 'close': raise OSError(SECRET)
        trace.stream = Faulty()
    r = trace.request('/result', ('path', job()))
    assert traced_call(r, 'store_result', lambda: 91) == 91
    original = TimeoutError(SECRET)
    def fail(): raise original
    with pytest.raises(TimeoutError) as got: traced_call(r, 'body_read', fail)
    assert got.value is original
    r.exception(original); r.finish()
    status = trace.close()
    assert not status['complete'] and status['issues']
    if output.exists():
        assert SECRET not in ''.join(p.read_text() for p in output.iterdir())


def test_active_request_is_explicitly_incomplete(tmp_path):
    trace = HttpPhaseTrace(tmp_path, True)
    trace.request('/result', ('path', job()))
    status = trace.close()
    assert not status['complete'] and status['active_requests'] == 1
    assert 'active_requests_at_close' in status['issues']
    assert status['tail']['snapshot_saved'] and status['tail']['active_requests'] == 1
    assert 'active_requests_at_close' in status['tail']['issues']
    assert [row['phase'] for row in tail_records(tmp_path)] == ['route_entry']


def test_arbitrary_fields_rows_phases_and_exception_text_are_rejected(tmp_path):
    trace = HttpPhaseTrace(tmp_path, True)
    r = trace.request('/result', ('path', job()))
    r.event('route_entry', Authorization=SECRET)
    r.event(SECRET)
    r.event('dispatch_exception', exception_type=SECRET)
    r.event('dispatch_exception', exception_type={SECRET: 'private'})
    trace.write([{'body': SECRET}])
    r.exception(ValueError(SECRET)); r.finish()
    status = trace.close()
    assert not status['complete'] and 'trace_field_rejected' in status['issues']
    assert 'trace_row_rejected' in status['issues']
    raw = (tmp_path / 'http_phase_trace.jsonl').read_text()
    assert SECRET not in raw and 'ValueError' in raw
    tail = (tmp_path / 'http_phase_trace_tail.jsonl').read_text()
    assert SECRET not in tail and 'ValueError' in tail
    assert status['tail']['dropped_events'] >= 5


def test_pending_next_buffer_is_bounded(tmp_path):
    trace = HttpPhaseTrace(tmp_path, True)
    r = trace.request('/next')
    for _ in range(100): r.event('next_job_begin')
    assert len(r.buffer) == MAX_PENDING_EVENTS
    r.next_result(dict(finished=True)); r.finish()
    status = trace.close()
    assert not status['complete'] and 'pending_trace_cap' in status['issues']


class FakeStore:
    def __init__(self, route, outcome='success'):
        self.deadline = time.monotonic() + 20
        self.current = ('synthetic-path', job())
        self.route, self.outcome = route, outcome
        self.calls = []
    def scene(self, worker): return b'fixture-scene-bytes'
    def next_job(self, worker, wait_sec):
        self.calls.append(('next', worker, wait_sec))
        if self.outcome == 'exception': raise TimeoutError(SECRET)
        if self.outcome == 'empty': return None
        if self.outcome == 'finished': return dict(finished=True)
        return dict(job=job(), binding={'private': SECRET}, remaining_sec=.5)
    def register(self, value):
        self.calls.append(('register', value)); return dict(worker_id='fixture-worker')
    def result(self, worker, value, failure, transport_timing):
        self.calls.append(('result', worker, value, failure, sorted(transport_timing)))
        if self.outcome == 'exception': raise ValueError(SECRET)
        return dict(accepted=not failure)


def dispatch(tmp_path, enabled, route, *, outcome='success', authorized=True,
             broken_read=False, broken_write=False, truncated=False, wrong_json=False):
    trace = HttpPhaseTrace(tmp_path, enabled)
    store = FakeStore(route, outcome)
    session = dict(session_id='render-' + '1' * 32, worker_files={'worker.py': '6' * 64},
                   max_frames=40, lifetime_sec=300)
    access = dict(allowed_peer='192.0.2.1', bearer_token=SECRET)
    handler = broker.handler_type(store, session, access, b'fixture-code-descriptor',
                                   b'fixture-code-archive', threading.Event(), trace)
    h = object.__new__(handler)
    raw = b'invalid JSON' if wrong_json else dumps(dict(payload=SECRET, state_sha256='5' * 64))
    h.command = 'POST' if route in ('/register', '/result', '/failure') else 'GET'
    h.path = route; h.client_address = ('192.0.2.1', 1)
    h.headers = {'Authorization': 'Bearer ' + (SECRET if authorized else 'wrong'),
        'X-Worker-Id': 'fixture-worker', 'Content-Length': str(len(raw) + (1 if truncated else 0))}
    h.close_connection = False
    h.request_version = h.protocol_version = 'HTTP/1.1'
    h.requestline = h.command + ' ' + route + ' HTTP/1.1'
    h.date_time_string = lambda: 'fixed fixture date'
    if broken_read:
        class BrokenRead:
            def read(self, size): raise TimeoutError(SECRET)
        h.rfile = BrokenRead()
    else: h.rfile = io.BytesIO(raw)
    class BrokenWrite(io.BytesIO):
        def write(self, raw): raise TimeoutError(SECRET)
    h.wfile = BrokenWrite() if broken_write else io.BytesIO()
    h.dispatch()
    result = (h.wfile.getvalue(), h.close_connection, store.calls)
    status = trace.close()
    return result, status, records(tmp_path) if enabled else []


@pytest.mark.parametrize('route,outcome', [('/session', 'success'), ('/scene', 'success'),
    ('/next', 'success'), ('/next', 'empty'), ('/next', 'finished'), ('/next', 'exception'),
    ('/register', 'success'), ('/result', 'success'), ('/result', 'exception'),
    ('/failure', 'success'), ('/unknown', 'success'), ('/render-kit.zip', 'success')])
def test_tracing_preserves_exact_http_bytes_headers_store_calls_and_close(tmp_path, route, outcome):
    on = tmp_path / 'on'; off = tmp_path / 'off'; on.mkdir(); off.mkdir()
    before, _, _ = dispatch(off, False, route, outcome=outcome)
    after, status, rows = dispatch(on, True, route, outcome=outcome)
    assert before == after
    assert status['complete']
    assert SECRET not in (on / 'http_phase_trace.jsonl').read_text()
    if route == '/next' and outcome == 'success':
        assert any(r['phase'] == 'next_job_claimed' and r['frame_index'] == 39 for r in rows)
    if route == '/next' and outcome == 'empty': assert rows == []
    if route in ('/unknown', '/render-kit.zip'): assert rows == []
    if route in ('/session', '/scene'):
        assert b'Connection: close\r\n' in after[0] and after[1]
    elif route in ('/register', '/result', '/failure') and outcome == 'success':
        assert b'Connection: close\r\n' not in after[0] and not after[1]
        assert [r['phase'] for r in rows] == ['route_entry', 'body_read_begin', 'body_read_end',
            'body_parse_begin', 'body_parse_end',
            ('store_register_begin' if route == '/register' else 'store_result_begin'),
            ('store_register_end' if route == '/register' else 'store_result_end'),
            'response_write_begin', 'response_write_end', 'request_end']


@pytest.mark.parametrize('fault', ['unauthorized', 'read_timeout', 'truncated', 'invalid_json'])
def test_original_http_rejection_is_preserved_and_failures_are_attributed(tmp_path, fault):
    on = tmp_path / 'on'; off = tmp_path / 'off'; on.mkdir(); off.mkdir()
    flags = dict(authorized=fault != 'unauthorized', broken_read=fault == 'read_timeout',
                 truncated=fault == 'truncated', wrong_json=fault == 'invalid_json')
    original, _, _ = dispatch(off, False, '/result', **flags)
    observed, status, rows = dispatch(on, True, '/result', **flags)
    assert observed == original and observed[1] and status['complete']
    assert SECRET not in (on / 'http_phase_trace.jsonl').read_text()
    if fault == 'unauthorized': assert rows == [] and status['requests'] == 0
    else:
        assert any(v['phase'] == 'dispatch_exception' for v in rows)
        if fault == 'read_timeout':
            assert any(v['phase'] == 'body_read_exception' and v['exception_type'] == 'TimeoutError' for v in rows)
        if fault == 'invalid_json':
            assert any(v['phase'] == 'body_parse_exception' for v in rows)


@pytest.mark.parametrize('route', ['/session', '/next', '/result'])
def test_response_write_failure_preserves_original_error_and_is_attributed(tmp_path, route):
    on = tmp_path / 'on'; off = tmp_path / 'off'; on.mkdir(); off.mkdir()
    original, _, _ = dispatch(off, False, route, broken_write=True)
    observed, status, rows = dispatch(on, True, route, broken_write=True)
    assert original == observed and original[1] and status['complete']
    assert any(v['phase'] == 'response_write_exception' and v['exception_type'] == 'TimeoutError' for v in rows)
    assert any(v['phase'] == 'dispatch_exception' for v in rows)
    assert rows[-1]['phase'] == 'request_end'
    assert SECRET not in (on / 'http_phase_trace.jsonl').read_text()


@pytest.mark.parametrize('operation', ['run', 'serve'])
@pytest.mark.parametrize('enabled', [False, True])
def test_cli_default_off_and_explicit_forwarding_without_starting_process(monkeypatch, tmp_path, operation, enabled):
    import sys
    from . import isolation
    base = tmp_path / 'session'; base.mkdir()
    args = ['render_broker', operation]
    for key, value in {'session': base / 'session.json', 'access': base / 'access.json',
                       'bundle': base / 'bundle', 'output': base / 'broker'}.items():
        args += ['--' + key, str(value)]
    if enabled: args.append('--http-phase-trace')
    monkeypatch.setattr(sys, 'argv', args)
    seen = []
    if operation == 'serve':
        monkeypatch.setattr(broker, 'serve', lambda parsed: seen.append(parsed.http_phase_trace))
        broker.main(); assert seen == [enabled]
        return
    monkeypatch.setattr(broker, 'load_session', lambda _: dict(session_id='render-' + '1' * 32,
        physics_output=str(tmp_path / 'case' / 'physics')))
    monkeypatch.setattr(broker, 'load_access', lambda _: None)
    monkeypatch.setattr(isolation, '_storage', lambda *_: (SimpleNamespace(validate=lambda *_a, **_k: None), {}))
    monkeypatch.setattr(broker.signal, 'signal', lambda *_: None)
    class Process:
        returncode = 0
        def poll(self): return 0
    def spawn(command, **kwargs):
        seen.append(command)
        return Process()
    monkeypatch.setattr(broker.subprocess, 'Popen', spawn)
    broker.main()
    assert len(seen) == 1 and ('--http-phase-trace' in seen[0]) is enabled
    assert seen[0].count('--http-phase-trace') == int(enabled)
    assert 'serve' in seen[0]


def test_capped_prefix_keeps_late_frame_claim_and_original_timeout_in_bounded_tail(tmp_path):
    trace = HttpPhaseTrace(tmp_path, True, max_events=3)
    early = trace.request('/result', ('path', job()))
    for _ in range(300): traced_call(early, 'store_result', lambda: 17)
    early.finish()
    prefix = (tmp_path/'http_phase_trace.jsonl').read_bytes()
    assert len(records(tmp_path)) == 3
    assert not (tmp_path/'http_phase_trace_tail.jsonl').exists()
    late_job = dict(job(), frame_index=697, sequence=698)
    claim = trace.request('/next')
    value = traced_call(claim, 'next_job', lambda:dict(job=late_job))
    claim.next_result(value)
    traced_call(claim, 'response_write', lambda:1); claim.finish()
    result = trace.request('/result', ('path', late_job))
    original = TimeoutError(SECRET)
    def fail(): raise original
    with pytest.raises(TimeoutError) as caught:
        traced_call(result, 'body_read', fail, declared_bytes=100)
    assert caught.value is original
    result.exception(original); result.finish()
    status = trace.close(); rows = tail_records(tmp_path)
    assert (tmp_path/'http_phase_trace.jsonl').read_bytes() == prefix
    assert status['complete'] is False and 'trace_cap' in status['issues']
    assert status['events'] == 3 and status['omitted_events'] > 600
    assert len(rows) == MAX_TAIL_EVENTS and status['tail']['evicted_events'] > 0
    assert status['tail']['snapshot_saved'] and status['tail']['snapshot_events'] == len(rows)
    assert status['tail']['retained_bytes'] == (tmp_path/'http_phase_trace_tail.jsonl').stat().st_size
    assert status['tail']['retained_bytes'] <= MAX_TAIL_BYTES
    assert status['tail']['full_session_coverage'] is False
    assert any(row['phase'] == 'next_job_claimed' and row['frame_index'] == 697 for row in rows)
    late = [row for row in rows if row.get('frame_index') == 697]
    assert late[-1]['phase'] == 'request_end'
    assert any(row['phase'] == 'body_read_exception' and row['exception_type'] == 'TimeoutError' for row in late)
    assert any(row['phase'] == 'dispatch_exception' and row['during_phase'] == 'body_read_exception' for row in late)
    assert all(row['sequence'] == 698 for row in late)
    assert SECRET not in ''.join(p.read_text() for p in tmp_path.iterdir())


@pytest.mark.parametrize('cap', ['events', 'bytes'])
def test_tail_count_and_byte_budgets_evict_old_rows_without_changing_prefix(tmp_path, cap):
    trace = HttpPhaseTrace(tmp_path, True, max_tail_events=3 if cap == 'events' else 256,
        max_tail_bytes=1200 if cap == 'bytes' else MAX_TAIL_BYTES)
    r = trace.request('/result', ('path', job()))
    for _ in range(20): traced_call(r, 'store_result', lambda:1)
    r.finish(); status = trace.close()
    prefix, tail = records(tmp_path), tail_records(tmp_path)
    assert status['complete'] is True and len(prefix) == 42
    assert 0 < len(tail) <= status['tail']['max_events']
    assert (tmp_path/'http_phase_trace_tail.jsonl').stat().st_size <= status['tail']['max_bytes']
    assert tail == prefix[-len(tail):] and tail[-1]['phase'] == 'request_end'
    assert status['tail']['evicted_events'] == len(prefix)-len(tail)
    assert status['tail']['full_session_coverage'] is False


def test_tail_row_larger_than_byte_budget_is_explicitly_dropped(tmp_path):
    trace = HttpPhaseTrace(tmp_path, True, max_tail_bytes=1)
    r = trace.request('/result', ('path', job())); r.finish()
    status = trace.close()
    assert len(records(tmp_path)) == 2 and tail_records(tmp_path) == []
    assert status['tail']['retained_bytes'] == 0 and status['tail']['dropped_events'] == 2
    assert 'tail_row_exceeds_byte_cap' in status['tail']['issues']
    assert status['tail']['full_session_coverage'] is False


@pytest.mark.parametrize('failure', ['prefix_open', 'prefix_write', 'prefix_short_write'])
def test_prefix_io_failure_does_not_disable_sanitized_tail(tmp_path, failure):
    prefix_path = tmp_path/'http_phase_trace.jsonl'
    if failure == 'prefix_open': prefix_path.mkdir()
    trace = HttpPhaseTrace(tmp_path, True); stream = trace.stream
    if failure != 'prefix_open':
        class BadPrefix:
            def write(self, raw):
                if failure == 'prefix_write': raise OSError(SECRET)
                return stream.write(raw[:3])
            def close(self): stream.close()
        trace.stream = BadPrefix()
    r = trace.request('/result', ('path', job()))
    assert traced_call(r, 'store_result', lambda:29) == 29
    r.exception(TimeoutError(SECRET)); r.finish()
    status = trace.close(); rows = tail_records(tmp_path)
    assert status['complete'] is False and status['events'] == 0
    assert status['tail']['snapshot_saved'] and len(rows) == 5
    assert rows[-1]['phase'] == 'request_end'
    assert any(row['phase'] == 'dispatch_exception' and row['exception_type'] == 'TimeoutError' for row in rows)
    assert SECRET not in (tmp_path/'http_phase_trace_tail.jsonl').read_text()


@pytest.mark.parametrize('failure', ['open', 'write', 'short_write', 'close'])
def test_tail_snapshot_failure_is_explicit_without_replacing_http_result(tmp_path, monkeypatch, failure):
    trace = HttpPhaseTrace(tmp_path, True)
    r = trace.request('/result', ('path', job()))
    assert traced_call(r, 'store_result', lambda:71) == 71
    r.finish()
    prefix = (tmp_path/'http_phase_trace.jsonl').read_bytes()
    original_open = Path.open
    class BadTail:
        def __init__(self, stream): self.stream = stream
        def __enter__(self): return self
        def __exit__(self, *args):
            self.stream.close()
            if failure == 'close': raise OSError(SECRET)
        def write(self, raw):
            if failure == 'write': raise OSError(SECRET)
            if failure == 'short_write': return self.stream.write(raw[:3])
            return self.stream.write(raw)
    def open_file(path, *args, **kwargs):
        if path.name == 'http_phase_trace_tail.jsonl':
            if failure == 'open': raise OSError(SECRET)
            return BadTail(original_open(path, *args, **kwargs))
        return original_open(path, *args, **kwargs)
    monkeypatch.setattr(Path, 'open', open_file)
    status = trace.close()
    assert status['complete'] is False and 'tail_write_failed' in status['issues']
    assert status['tail']['snapshot_saved'] is False and status['tail']['snapshot_events'] == 0
    assert 'tail_write_failed' in status['tail']['issues']
    assert (tmp_path/'http_phase_trace.jsonl').read_bytes() == prefix
    assert SECRET not in (tmp_path/'http_phase_trace_status.json').read_text()


def test_tail_memory_failure_does_not_replace_original_callback(tmp_path):
    trace = HttpPhaseTrace(tmp_path, True)
    class BadTail:
        def __len__(self): return 0
        def __iter__(self): return iter(())
        def append(self, raw): raise MemoryError(SECRET)
    trace.tail = BadTail()
    r = trace.request('/result', ('path', job()))
    assert traced_call(r, 'store_result', lambda:19) == 19
    r.finish(); status = trace.close()
    assert len(records(tmp_path)) == 4 and tail_records(tmp_path) == []
    assert status['tail']['dropped_events'] == 4
    assert 'tail_buffer_failed' in status['issues'] and status['complete'] is False
    assert SECRET not in ''.join(p.read_text() for p in tmp_path.iterdir())
