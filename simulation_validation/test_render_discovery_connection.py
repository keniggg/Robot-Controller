"""Actual stdlib HTTP parsing over in-memory bytes; no socket/GPU/physics claim."""
import http.client
from http.server import BaseHTTPRequestHandler
import io
from types import SimpleNamespace
import pytest
from . import windows_render_worker as worker
from .render_broker import write_http_reply
from .gpu_wire import sha


def response(value, *, close=False):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_): pass
    h = object.__new__(Handler)
    h.request_version = h.protocol_version = 'HTTP/1.1'
    h.requestline = 'GET /session HTTP/1.1'; h.command = 'GET'
    h.close_connection = False; h.wfile = io.BytesIO()
    write_http_reply(h, value, close=close)
    return h.wfile.getvalue(), h.close_connection


@pytest.mark.parametrize('close_discovery', [False, True])
@pytest.mark.parametrize('setup_route,submit_route', [('/session','/register'),('/scene','/result')])
def test_cold_setup_uses_fresh_connection_without_resending(monkeypatch, close_discovery, setup_route, submit_route):
    connections = []; sent = []; cert = b'fixture pinned certificate'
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
            value = {'session_id': 'fixture'} if route == '/session' else (b'fixture-scene-archive' if route=='/scene' else {'worker_id': 'fixture'})
            raw, _ = response(value, close=route == setup_route and close_discovery)
            return io.BytesIO(raw)
    class Connection(http.client.HTTPConnection):
        def __init__(self, host, port, **kw):
            super().__init__(host, port, timeout=kw['timeout']); connections.append(self)
        def connect(self): self.sock = Socket()
    monkeypatch.setattr(worker.ssl, 'create_default_context', lambda **_: SimpleNamespace())
    monkeypatch.setattr(worker.http.client, 'HTTPSConnection', Connection)
    client = worker.Client(dict(certificate_pem='fixture', certificate_sha256=sha(cert), bearer_token='fixture'))
    assert client.request(setup_route,binary=setup_route=='/scene') == ({'session_id': 'fixture'} if setup_route=='/session' else b'fixture-scene-archive')
    # Model a server-side idle close during cold OpenGL initialization. The
    # subsequent request can write locally yet receives EOF at status parsing.
    for conn in connections:
        if conn.sock is not None: conn.sock.expired = True
    if not close_discovery:
        with pytest.raises(http.client.RemoteDisconnected): client.request(submit_route, {'fixture': True})
        assert len(connections) == 1
    else:
        assert client.request(submit_route, {'fixture': True}) == {'worker_id': 'fixture'}
        assert client.request('/next') == {'worker_id': 'fixture'}
        assert len(connections) == 2
    assert sent.count(submit_route) == 1
    client.close()


def test_discovery_payload_is_exact_and_active_replies_keep_their_connection():
    value = {'session_id': 'render-fixture', 'worker_files': {'x': 'y'}, 'max_frames': 2, 'lifetime_sec': 1800.}
    old, _ = response(value); new, closed = response(value, close=True)
    assert old.split(b'\r\n\r\n', 1)[1] == new.split(b'\r\n\r\n', 1)[1]
    assert b'Connection: close\r\n' in new and closed
    active, closed = response({'accepted': True})
    assert b'Connection: close' not in active and not closed
