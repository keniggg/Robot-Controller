"""Real spool/codec round trip with an explicitly synthetic renderer, no physical/GPU claims."""
import json
from pathlib import Path
import threading
import time
from types import SimpleNamespace
import numpy as np
import pytest
from .gpu_wire import atom, loads
from .render_channel import RemoteRenderer
from .test_render_wire import scene, reply, pixels


def context(tmp_path):
    source, manifest = scene(tmp_path); manifest['run_id'] = 'mujoco-'+'2'*32
    class MockMj:
        @staticmethod
        def mj_getState(model, data, out, spec): out[:] = data.state
    return dict(scene=source, manifest=manifest, mj=MockMj, np=np, spec=8191, model=None)


def make_channel(tmp_path):
    c = context(tmp_path); output = tmp_path/'case/physics'; output.mkdir(parents=True)
    s = dict(schema=1, kind='isolated_windows_rgbd_render', session_id='render-'+'1'*32,
        purpose='historical_optical_qualification',
        cpu_fallback=False, physics_owner='Ubuntu', max_frames=3, lifetime_sec=60, physics_output=str(output))
    session = tmp_path/'session.json'; atom(session, s); (tmp_path/'broker').mkdir()
    atom(tmp_path/'broker/worker_status.json', dict(session_id=s['session_id'], status='ready',
        worker_id='synthetic-unit-worker', received_monotonic_ns=time.monotonic_ns()))
    channel = RemoteRenderer(c, output, session, 1794361000000000001)
    atom(channel.root/'worker_status.json', loads((tmp_path/'broker/worker_status.json').read_bytes()))
    data = SimpleNamespace(time=.068, state=np.array([.068, -.0, 1.2345678901234567]))
    return channel, data


@pytest.mark.parametrize('new_codec', [False, True])
@pytest.mark.parametrize('capture_age_sec', [None, .005])
def test_exact_spooled_frame_then_no_frame_reuse(tmp_path, new_codec, capture_age_sec):
    channel, data = make_channel(tmp_path); errors = []
    def synthetic_worker():
        try:
            request = channel.root/'000000/request.json'; deadline = time.monotonic()+5
            while not request.exists():
                if time.monotonic() > deadline: raise TimeoutError('unit producer absent')
                time.sleep(.001)
            value = reply(loads(request.read_bytes()))
            if new_codec:
                from .render_wire_v2 import encode_pixels
                value.update(encode_pixels(*pixels()))
            atom(request.parent/'response.json', value)
        except BaseException as exc: errors.append(exc)
    worker = threading.Thread(target=synthetic_worker); worker.start()
    capture = None if capture_age_sec is None else time.monotonic_ns()-round(capture_age_sec*1e9)
    before = data.state.tobytes(); rgb, depth = channel.capture(data, 0, 2, 0, capture_monotonic_ns=capture); worker.join(5)
    assert not errors and not worker.is_alive()
    assert data.state.tobytes() == before
    expected = pixels(); assert rgb.tobytes() == expected[0].tobytes() and depth.tobytes() == expected[1].tobytes()
    receipt = loads((channel.root/'000000/consumed.json').read_bytes())
    assert receipt['stamp_ns'] == 1794361000068000001 and receipt['sequence'] == 2
    if capture is not None:
        job=loads((channel.root/'000000/request.json').read_bytes())
        assert job['created_monotonic_ns']==capture and job['deadline_monotonic_ns']==capture+120*10**9
    with pytest.raises(ValueError): channel.capture(data, 0, 2, 0)
    channel.close()
    with pytest.raises(RuntimeError): channel.capture(data, 0, 3, 1)


def test_capture_deadline_includes_dispatch_delay_and_never_restarts(tmp_path):
    channel,data=make_channel(tmp_path);channel.count=1
    try:
        with pytest.raises(TimeoutError,match='before render dispatch'):
            channel.capture(data,0,2,1,capture_monotonic_ns=time.monotonic_ns()-3_000_000_000)
        assert not (channel.root/'000001/request.json').exists()
        assert (channel.root/'000001/cancelled.json').exists()
        assert channel.failure is not None
    finally:channel.close()


def test_stale_worker_fails_without_publishing_request_or_local_fallback(tmp_path):
    channel, data = make_channel(tmp_path)
    status_path = channel.root/'worker_status.json'
    status = loads(status_path.read_bytes()); status['received_monotonic_ns'] -= 7_000_000_000; atom(status_path, status)
    with pytest.raises(RuntimeError): channel.capture(data, 0, 2, 0)
    assert not (channel.root/'000000/request.json').exists()
    assert (channel.root/'000000/cancelled.json').exists() and channel.metrics()['ubuntu_opengl_calls'] == 0
    with pytest.raises(RuntimeError): channel.capture(data, 0, 2, 0)
    channel.close()


def test_mutable_heartbeat_comes_only_from_the_producer_spool(tmp_path):
    channel, _ = make_channel(tmp_path)
    external = channel.session_path.parent/'broker/worker_status.json'
    external.write_text('invalid mutable external content')
    assert channel.status()['worker_id'] == 'synthetic-unit-worker'
    channel.close()


def test_remote_camera_constructor_never_constructs_local_opengl(tmp_path, monkeypatch):
    from . import live_telemetry
    c = context(tmp_path); output = tmp_path/'out'; output.mkdir()
    class MockRemote:
        renderer_name = 'synthetic remote constructor test'
        def __init__(self, *_): pass
        def close(self): pass
    from . import render_channel
    monkeypatch.setattr(render_channel, 'RemoteRenderer', MockRemote)
    # MockMj has no Renderer member: any accidental local creation fails.
    camera = live_telemetry.CameraTelemetry(c, output, sample_hz=15, render_session=tmp_path/'unused')
    assert camera.renderer is None and camera.remote_renderer is not None
    camera.close()


def test_windows_client_pins_before_credentials_and_reuses_connection(monkeypatch):
    from . import windows_render_worker as w
    from .gpu_wire import sha
    events = []
    class Sock:
        def getpeercert(self, **_): events.append('certificate'); return b'unit certificate'
        def setsockopt(self, *_): pass
    class Conn:
        def __init__(self, *_args, **_kwargs): self.sock = None; events.append('new')
        def connect(self): self.sock = Sock(); events.append('connect')
        def close(self): self.sock = None
        def request(self, *args, **kwargs): events.append('authenticated_request')
        def getresponse(self): return SimpleNamespace(status=200, read=lambda _: b'null')
    monkeypatch.setattr(w.ssl, 'create_default_context', lambda **_: SimpleNamespace())
    monkeypatch.setattr(w.http.client, 'HTTPSConnection', Conn)
    access = dict(certificate_pem='unit', certificate_sha256=sha(b'unit certificate'), bearer_token='unit secret')
    client = w.Client(access); client.request('/session'); client.request('/next')
    assert events == ['new', 'connect', 'certificate', 'authenticated_request', 'authenticated_request']
    client.close(); events.clear(); access['certificate_sha256'] = '0'*64
    with pytest.raises(w.ssl.SSLError): client.request('/session')
    assert 'authenticated_request' not in events


def test_windows_package_changes_require_local_review(tmp_path):
    from .windows_render_worker import FILES, checked_package
    from .gpu_wire import sha
    for name in FILES: (tmp_path/name).write_bytes(b'unit source')
    atom(tmp_path/'reviewed_files.json', {name: sha(b'unit source') for name in FILES})
    checked_package(tmp_path)
    (tmp_path/FILES[0]).write_bytes(b'changed')
    with pytest.raises(ValueError): checked_package(tmp_path)


def test_no_actual_gpu_qualification_cannot_authorize_complete_task(tmp_path):
    from .render_channel import require_qualified
    c = context(tmp_path)
    with pytest.raises(KeyError): require_qualified(dict(purpose='complete_closure_task'), c['manifest'])
