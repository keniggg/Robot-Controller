"""Mock activation diagnostics only: no GPU, network, service or physical stepping."""
import base64
import json
import struct
from types import SimpleNamespace

import pytest

from . import windows_render_worker as worker
from .gpu_wire import dumps, loads, sha
from .render_wire import identity


def job(index=0):
    source_time = .068 + index * .002
    raw = struct.pack('<3d', source_time, -.0, 1.2345678901234567)
    return dict(schema=1, kind='actual_state_rgbd_render', session_id='render-'+'1'*32,
        run_id='mujoco-'+'2'*32, scene_sha256='3'*64, model_sha256='4'*64,
        state_sha256=sha(raw), frame_index=index, sequence=index+2, cycle=0,
        epoch_ns=1794361000000000001,
        stamp_ns=1794361000000000001+round(source_time*1e9), simulation_time_sec=source_time,
        state_b64=base64.b64encode(raw).decode(), state_size=3, state_spec=8191,
        created_monotonic_ns=1000000000000, deadline_monotonic_ns=1002000000000)


class MockActivation:
    def __init__(self, tmp_path, monkeypatch, fail_at=None, completed_frames=0):
        self.now = 100.; self.monotonic_calls = 0; self.events = []; self.poll_starts = []
        self.fail_at = fail_at; self.completed_frames = completed_frames
        self.error = RuntimeError('injected original activation failure')
        self.poll_delay = .1; self.render_sec = .3; self.encode_sec = .1
        self.render_delay = .4; self.submitted = []; self.replies = []
        self.frame = 0; self.jobs = []; self.renderer_close_error = self.client_close_error = False
        self.output = tmp_path/'activation'
        self.files = {'windows_render_worker.py': '5'*64}
        self.session = dict(session_id=job()['session_id'], worker_files=self.files,
            lifetime_sec=60., max_frames=1000)
        case = self

        class MockRenderer:
            def __init__(self):
                self.scene = None; self.attempts = 0; self.report = {'mock_renderer': True}

            def load(self, _output, binding, raw):
                case.events.append('scene_load'); case.now += .1
                assert raw == b'mock scene'
                case.maybe_fail('scene_load')
                self.scene = binding

            def render(self, request, _session, worker_id):
                case.events.append('render_encode'); case.now += case.render_delay
                case.maybe_fail('render_encode')
                reply = dict(identity(request), worker_id=worker_id, renderer=self.report,
                    render_sec=case.render_sec, encode_sec=case.encode_sec,
                    encoding='zlib_rgb8_depth_f32le', pixels_sha256='6'*64,
                    pixels_b64='cGl4ZWxzLW11c3Qtbm90LWxlYWs=')
                case.replies.append(reply)
                return reply

            def close(self):
                case.events.append('renderer_close')
                if case.renderer_close_error: raise OSError('mock renderer cleanup error')

        class MockClient:
            worker_id = None

            def request(self, route, value=None, binary=False):
                case.events.append(route)
                if route == '/register': return {'worker_id': 'mock-worker'}
                if route == '/next':
                    case.poll_starts.append(case.now); case.now += case.poll_delay
                    case.maybe_fail('poll')
                    if case.frame > case.completed_frames: return {'finished': True}
                    request = job(case.frame); case.jobs.append(request)
                    return dict(job=request, remaining_sec=2.,
                        binding={'private_unselected_text': 'must-not-appear-in-context'})
                if route == '/scene':
                    assert binary
                    case.now += .2; case.maybe_fail('scene_fetch')
                    return b'mock scene'
                if route == '/result':
                    assert value is case.replies[-1]
                    case.submitted.append(dumps(value)); case.now += .1
                    case.maybe_fail('result_submit')
                    if case.fail_at == 'result_reject' and case.frame == case.completed_frames:
                        return {'accepted': False}
                    case.frame += 1
                    return {'accepted': True}
                raise AssertionError('unexpected mock route')

            def close(self):
                case.events.append('client_close')
                if case.client_close_error: raise OSError('mock client cleanup error')

        self.client = MockClient()
        monkeypatch.setattr(worker, 'RenderOnly', MockRenderer)
        monkeypatch.setattr(worker, 'time', SimpleNamespace(monotonic=self.monotonic,
            sleep=lambda seconds: setattr(self, 'now', self.now+seconds)))

    def monotonic(self):
        self.monotonic_calls += 1
        return self.now

    def maybe_fail(self, stage):
        if self.fail_at == stage and self.frame == self.completed_frames: raise self.error

    def run(self):
        worker.activation(self.client, self.session, self.output, self.files, None)

    def results(self):
        return loads((self.output/'results.json').read_bytes())


@pytest.mark.parametrize('failure,stage,has_frame,has_reply', [
    ('poll', 'poll', False, False),
    ('scene_fetch', 'scene_load', True, False),
    ('scene_load', 'scene_load', True, False),
    ('render_encode', 'render_encode', True, False),
    ('result_submit', 'result_submit', True, True),
])
def test_original_failure_stage_identity_and_elapsed_budget(tmp_path, monkeypatch,
        failure, stage, has_frame, has_reply):
    case = MockActivation(tmp_path, monkeypatch, failure)
    with pytest.raises(RuntimeError) as caught: case.run()
    assert caught.value is case.error
    result = case.results(); context = result['failure_context']
    assert context['stage'] == stage
    assert context['frame_identity'] == (identity(case.jobs[-1]) if has_frame else None)
    elapsed = case.now-case.poll_starts[-1]
    assert context['frame_poll_elapsed_sec'] == pytest.approx(elapsed)
    assert context['activation_elapsed_sec'] == pytest.approx(case.now-100.)
    assert context['activation_remaining_sec'] == pytest.approx(160.-case.now)
    if has_frame: assert context['frame_remaining_sec'] == pytest.approx(2.-elapsed)
    else: assert context['frame_remaining_sec'] is None
    for key in ('render_sec', 'encode_sec'):
        if has_reply: assert context[key] == getattr(case, key)
        else: assert key not in context
    assert result['frames'] == 0 and result['failure'] == 'RuntimeError: '+str(case.error)
    assert result['physical_steps'] == result['blocked_step_attempts'] == result['complete_task_trials'] == 0
    assert case.events.count('/next') == 1
    assert case.events.count('/result') == int(has_reply)
    assert case.events[-2:] == ['renderer_close', 'client_close']
    assert case.client.worker_id is None
    assert 'pixels' not in json.dumps(context) and 'must-not-appear' not in json.dumps(context)


def test_expired_transfer_keeps_identity_and_negative_remaining_without_render(tmp_path, monkeypatch):
    case = MockActivation(tmp_path, monkeypatch); case.poll_delay = 2.25
    with pytest.raises(TimeoutError, match='capture expired in transfer'): case.run()
    context = case.results()['failure_context']
    assert context['stage'] == 'poll' and context['frame_identity'] == identity(case.jobs[0])
    assert context['frame_poll_elapsed_sec'] == 2.25 and context['frame_remaining_sec'] == -.25
    assert case.events == ['/register', '/next', 'renderer_close', 'client_close']


@pytest.mark.parametrize('expired_budget', ['frame', 'activation'])
def test_completed_render_encode_retained_on_expiry_before_post(tmp_path, monkeypatch, expired_budget):
    case = MockActivation(tmp_path, monkeypatch)
    if expired_budget == 'frame':
        case.render_delay = 2.25; case.render_sec = 2.; case.encode_sec = .25
    else:
        case.session['lifetime_sec'] = .5
    with pytest.raises(TimeoutError, match='capture expired during Windows rendering'): case.run()
    context = case.results()['failure_context']
    assert context['stage'] == 'before_result'
    assert context['frame_identity'] == identity(case.jobs[0])
    assert context['render_sec'] == case.render_sec and context['encode_sec'] == case.encode_sec
    assert context['frame_remaining_sec'] == pytest.approx(2.-(case.now-100.))
    assert context['activation_remaining_sec'] == pytest.approx(100.+case.session['lifetime_sec']-case.now)
    assert context['frame_remaining_sec' if expired_budget == 'frame' else 'activation_remaining_sec'] < 0
    assert '/result' not in case.events and len(case.replies) == 1
    assert (case.output/'frames.jsonl').read_bytes() == b''


def test_rejected_post_preserves_completed_reply_and_does_not_retry(tmp_path, monkeypatch):
    case = MockActivation(tmp_path, monkeypatch, 'result_reject')
    with pytest.raises(RuntimeError, match='Ubuntu rejected expired render; no retry'): case.run()
    context = case.results()['failure_context']
    assert context['stage'] == 'result_submit' and case.results()['frames'] == 0
    assert context['render_sec'] == .3 and context['encode_sec'] == .1
    assert case.submitted == [dumps(case.replies[0])]
    assert case.events.count('/result') == 1 and (case.output/'frames.jsonl').read_bytes() == b''


def test_success_preserves_result_fields_packet_bytes_call_order_and_clock_calls(tmp_path, monkeypatch):
    case = MockActivation(tmp_path, monkeypatch); case.run()
    assert case.results() == dict(session_id=case.session['session_id'], frames=1, failure=None,
        physical_steps=0, blocked_step_attempts=0, complete_task_trials=0, wall_sec=case.now-100.)
    assert case.submitted == [dumps(case.replies[0])]
    assert loads((case.output/'frames.jsonl').read_bytes()) == {
        key: value for key, value in case.replies[0].items() if key != 'pixels_b64'}
    assert case.events == ['/register', '/next', '/scene', 'scene_load', 'render_encode',
        '/result', '/next', 'renderer_close', 'client_close']
    assert case.monotonic_calls == 9  # Existing success path, no diagnostic clock calls.


def test_next_poll_failure_does_not_reuse_previously_accepted_frame_or_timing(tmp_path, monkeypatch):
    case = MockActivation(tmp_path, monkeypatch, 'poll', completed_frames=1)
    with pytest.raises(RuntimeError) as caught: case.run()
    assert caught.value is case.error
    result = case.results(); context = result['failure_context']
    assert result['frames'] == 1 and context['stage'] == 'poll'
    assert context['frame_identity'] is context['frame_remaining_sec'] is None
    assert context['frame_poll_elapsed_sec'] == pytest.approx(.1)
    assert 'render_sec' not in context and 'encode_sec' not in context
    assert len(case.submitted) == 1


def test_failed_second_frame_selects_current_identity_not_last_success(tmp_path, monkeypatch):
    case = MockActivation(tmp_path, monkeypatch, 'render_encode', completed_frames=1)
    with pytest.raises(RuntimeError): case.run()
    result = case.results(); context = result['failure_context']
    assert result['frames'] == 1
    assert context['frame_identity'] == identity(case.jobs[1])
    assert context['frame_identity'] != identity(case.jobs[0])
    assert 'render_sec' not in context and 'encode_sec' not in context
    assert case.events.count('/scene') == 1 and len(case.submitted) == 1


@pytest.mark.parametrize('error_site', ['snapshot', 'result_write', 'renderer_close', 'client_close'])
def test_diagnostic_and_cleanup_errors_do_not_replace_original_failure(tmp_path, monkeypatch, error_site):
    case = MockActivation(tmp_path, monkeypatch, 'render_encode')
    def broken_snapshot(*_): raise RuntimeError('private diagnostic exception text')
    original_atom = worker.atom
    def broken_result_write(path, value):
        if path.name == 'results.json': raise OSError('mock full diagnostic volume')
        return original_atom(path, value)
    if error_site == 'snapshot': monkeypatch.setattr(worker, 'failure_snapshot', broken_snapshot)
    elif error_site == 'result_write': monkeypatch.setattr(worker, 'atom', broken_result_write)
    elif error_site == 'renderer_close': case.renderer_close_error = True
    elif error_site == 'client_close': case.client_close_error = True
    with pytest.raises(RuntimeError) as caught: case.run()
    assert caught.value is case.error
    assert case.events[-2:] == ['renderer_close', 'client_close']
    if error_site != 'result_write':
        result = case.results()
        assert result['failure'] == 'RuntimeError: '+str(case.error)
        if error_site == 'snapshot':
            assert result['failure_context'] == dict(stage='render_encode', diagnostic_error_type='RuntimeError')


def test_result_write_error_on_otherwise_success_is_still_raised(tmp_path, monkeypatch):
    case = MockActivation(tmp_path, monkeypatch); original_atom = worker.atom
    def broken_result_write(path, value):
        if path.name == 'results.json': raise OSError('mock full diagnostic volume')
        return original_atom(path, value)
    monkeypatch.setattr(worker, 'atom', broken_result_write)
    with pytest.raises(OSError, match='mock full diagnostic volume'): case.run()
    assert case.events[-1] == 'client_close'


@pytest.mark.parametrize('invalid_identity', [False, True])
def test_snapshot_selects_valid_identity_and_durations_only(invalid_identity):
    request = job(697)
    request.update(bearer_token='private-token', state_b64='private-state', pixels_b64='private-pixels')
    if invalid_identity: request['run_id'] = 'private-invalid-run-id'
    reply = dict(render_sec=2.1, encode_sec=.11, pixels_b64='private-pixels',
        worker_id='private-worker-id', renderer={'unselected': 'private-driver-text'})
    context = worker.failure_snapshot('before_result', request, reply, 100., 2., 102., 90., 180., 102.3)
    assert context['frame_identity'] == (None if invalid_identity else identity(request))
    assert context['render_sec'] == 2.1 and context['encode_sec'] == .11
    assert 'private-' not in json.dumps(context) and 'pixels' not in json.dumps(context)


@pytest.mark.parametrize('value', [float('nan'), float('inf'), -1., True, 'private-text'])
def test_snapshot_drops_invalid_reply_timings(value):
    context = worker.failure_snapshot('result_submit', job(),
        dict(render_sec=value, encode_sec=.1), 100., 2., 102., 90., 180., 101.)
    assert 'render_sec' not in context and context['encode_sec'] == .1
    dumps(context)
