"""Actual broker reply and original stdlib client over memory, not a network/GPU test.

The controlled idle event represents server closure while a render exceeds
its five-second connection idle allowance. No test sleeps or renders frames.
"""
from copy import deepcopy
import http.client
import io
from types import SimpleNamespace as NS

import pytest

from . import windows_render_worker as worker
from .gpu_wire import dumps, loads, sha
from .render_broker import handler_type
from .test_render_wire import request


def session(policy):
    value = dict(session_id='render-'+'1'*32, worker_files={'worker.py':'a'*64},
        max_frames=2, lifetime_sec=1800., purpose='complete_closure_task', task_clock_mode='physics')
    if policy is not None:
        value['transport_policy'] = dict(schema=1,
            name='source_time_functional_%ds_v1'%policy, warm_frame_wall_budget_sec=float(policy))
    return value


def next_value(kind):
    if kind == 'empty':
        return None
    if kind == 'finished':
        return dict(finished=True)
    job = request(); job['frame_index'] = 1
    return dict(job=job, remaining_sec=30., binding={'immutable_scene':'fixture'})


def actual_next_response(policy, value):
    """Dispatch the real broker GET /next and retain its exact HTTP bytes."""
    calls = []
    def next_job(worker_id, *, wait_sec):
        calls.append((worker_id, wait_sec))
        return deepcopy(value)
    store = NS(deadline=10.**30, current=None, next_job=next_job)
    Handler = handler_type(store, session(policy),
        dict(allowed_peer='192.168.26.1', bearer_token='fixture'),
        b'fixture-descriptor', b'fixture-archive',
        NS(is_set=lambda:False), NS(request=lambda *_:None))
    handler = object.__new__(Handler)
    handler.request_version = handler.protocol_version = 'HTTP/1.1'
    handler.requestline = 'GET /next HTTP/1.1'; handler.command = 'GET'; handler.path = '/next'
    handler.client_address = ('192.168.26.1', 12345)
    handler.headers = {'Authorization':'Bearer fixture', 'X-Worker-Id':'fixture-worker'}
    handler.close_connection = False; handler.wfile = io.BytesIO()
    handler.dispatch()
    assert calls == [('fixture-worker', .030)]
    return handler.wfile.getvalue(), handler.close_connection


@pytest.mark.parametrize('policy', [None, 4, 30])
@pytest.mark.parametrize('kind', ['empty', 'finished', 'job'])
def test_only_30s_nonempty_claim_closes_connection_and_payload_is_exact(policy, kind):
    value = next_value(kind); before = dumps(value)
    raw, closed = actual_next_response(policy, value)
    headers, body = raw.split(b'\r\n\r\n', 1)
    assert headers.startswith(b'HTTP/1.1 200 ')
    assert body == before == dumps(value)
    expected_close = policy == 30 and kind == 'job'
    assert closed is expected_close
    assert (b'Connection: close' in headers) is expected_close
    assert b'Cache-Control: no-store' in headers


@pytest.mark.parametrize('policy', [4, 30])
def test_long_render_idle_uses_original_fresh_tls_only_when_job_response_closed(monkeypatch, policy):
    from .test_render_discovery_connection import response
    connections = []; sent = []; cert = b'fixture pinned certificate'
    value = next_value('job'); next_raw, next_closed = actual_next_response(policy, value)
    class Socket:
        def __init__(self): self.expired = False; self.outbound = bytearray()
        def getpeercert(self, **_): return cert
        def setsockopt(self, *_): pass
        def close(self): pass
        def sendall(self, raw): self.outbound.extend(raw)
        def makefile(self, *_):
            route = bytes(self.outbound).split(b' ', 2)[1].decode()
            self.outbound.clear(); sent.append(route)
            if self.expired: return io.BytesIO(b'')
            if route == '/next': return io.BytesIO(next_raw)
            assert route == '/result'
            raw, _ = response({'accepted':True})
            return io.BytesIO(raw)
    class Connection(http.client.HTTPConnection):
        def __init__(self, host, port, **kwargs):
            assert host == '192.168.26.129' and port == 8770 and kwargs['timeout'] == 5.
            super().__init__(host, port, timeout=kwargs['timeout']); connections.append(self)
        def connect(self): self.sock = Socket()
    monkeypatch.setattr(worker.ssl, 'create_default_context', lambda **_:NS())
    monkeypatch.setattr(worker.http.client, 'HTTPSConnection', Connection)
    client = worker.Client(dict(certificate_pem='fixture', certificate_sha256=sha(cert),
        bearer_token='fixture'))
    try:
        assert client.request('/next') == loads(dumps(value))
        # Explicit fixture scheduler: server idle timeout happened during a
        # >5-second render. Neither the real clock nor source time advances.
        for conn in connections:
            if conn.sock is not None: conn.sock.expired = True
        if policy == 30:
            assert next_closed and client.conn.sock is None
            assert client.request('/result', {'fixture':True}) == {'accepted':True}
            assert len(connections) == 2
        else:
            assert not next_closed
            with pytest.raises(http.client.RemoteDisconnected):
                client.request('/result', {'fixture':True})
            assert len(connections) == 1
        assert sent == ['/next', '/result']  # No resubmission or active-frame retry.
    finally:
        client.close()
