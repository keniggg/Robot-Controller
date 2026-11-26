"""Finite authenticated Windows render-data relay, isolated from physical devices."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import os
from pathlib import Path
import signal
import socket
import socketserver
import ssl
import subprocess
import threading
import time
import uuid

from .gpu_probe_delivery import authorized, load_access
from .gpu_wire import MAX_BYTES, atom, dumps, loads, sha
from .render_channel import load_session
from .render_wire_v2 import identity, scene_key, validate_renderer, validate_request
from .render_handoff import validate_metadata, wait_validated_receipt
from .render_spool import publish
from .render_http_trace import HttpPhaseTrace, traced_call


class Store:
    def __init__(self, session, output):
        self.session = session; self.output = Path(output)
        self.root = Path(session['physics_output'])/'render_channel'
        self.worker = None; self.current = None; self.index = 0; self.failed = False; self.closed = False
        self.binding = None; self.last_touch = 0; self.lock = threading.RLock()
        self.deadline = time.monotonic() + session['lifetime_sec']
        self.events = (self.output/'events.jsonl').open('x', buffering=1)
        atom(self.output/'worker_status.json', dict(status='waiting_for_worker', session_id=session['session_id']))

    def emit(self, kind, **values):
        self.events.write(dumps(dict(event=kind, utc_ns=time.time_ns(), monotonic_ns=time.monotonic_ns(), **values)).decode()+'\n')

    def fresh(self):
        if self.closed or self.failed or time.monotonic() >= self.deadline: raise ValueError('render activation failed/expired')

    def register(self, report):
        with self.lock:
            self.fresh()
            if self.worker or report.get('session_id') != self.session['session_id']:
                raise ValueError('fresh single render worker required')
            if report.get('files') != self.session['worker_files']:
                raise ValueError('renderer executable sources differ from frozen activation')
            validate_renderer(report['renderer'])
            self.worker = dict(report, worker_id='render-worker-'+uuid.uuid4().hex)
            atom(self.output/'worker_registration.json', self.worker); self.touch()
            self.emit('worker_registered', worker_id=self.worker['worker_id'], renderer=report['renderer'])
            return dict(worker_id=self.worker['worker_id'])

    def touch(self):
        now = time.monotonic_ns()
        if self.worker and now-self.last_touch >= 250_000_000:
            status = dict(status='ready', session_id=self.session['session_id'],
                worker_id=self.worker['worker_id'], received_monotonic_ns=now, accepted=self.index)
            atom(self.output/'worker_status.json', status)
            if self.root.exists():
                if self.root.resolve(strict=True) != self.root.absolute(): raise ValueError('render spool symlink forbidden')
                atom(self.root/'worker_status.json', status)
            self.last_touch = now

    def check_worker(self, worker_id):
        self.fresh()
        if not self.worker or worker_id != self.worker['worker_id']: raise ValueError('unregistered renderer')
        self.touch()

    def load_binding(self):
        if self.binding is not None: return self.binding
        path = self.root/'binding.json'
        if not path.exists(): return None
        if path.resolve(strict=True) != path.absolute(): raise ValueError('render spool symlink forbidden')
        value = loads(path.read_bytes())
        if (value['session_id'] != self.session['session_id']
                or value['scene_sha256'] != scene_key(value['manifest'])):
            raise ValueError('scene binding differs')
        self.binding = value
        return value

    def scene(self, worker_id):
        with self.lock:
            self.check_worker(worker_id); value = self.load_binding()
            if value is None: raise ValueError('no actual scene yet')
            p = self.root/'scene.zip'
            if p.resolve(strict=True) != p.absolute() or p.stat().st_size != value['archive_bytes']:
                raise ValueError('scene archive source changed')
            raw = p.read_bytes()
            if sha(raw) != value['archive_sha256']: raise ValueError('scene archive hash differs')
            return raw

    def next_job(self, worker_id, wait_sec=0.):
        with self.lock:
            if not 0 <= wait_sec <= .030: raise ValueError('bounded spool wait required')
            self.check_worker(worker_id)
            if self.current: raise ValueError('one outstanding frame only; no reissue')
            if self.index >= self.session['max_frames'] or (self.root/'closed.json').exists():
                return dict(finished=True)
            binding = self.load_binding()
            if binding is None: return None
            p = self.root/('%06d' % self.index)/'request.json'
            until = min(time.monotonic()+wait_sec, self.deadline)
            while not p.exists():
                if (self.root/'closed.json').exists(): return dict(finished=True)
                if time.monotonic() >= until: return None
                time.sleep(.001); self.fresh()
            if p.resolve(strict=True) != p.absolute(): raise ValueError('render request symlink forbidden')
            job = loads(p.read_bytes()); validate_request(job, self.session)
            if (job['frame_index'] != self.index or job['run_id'] != binding['run_id']
                    or job['scene_sha256'] != binding['scene_sha256']
                    or any(job[k] != binding['manifest'][k] for k in ('model_sha256', 'state_size', 'state_spec'))):
                raise ValueError('actual scene/state binding differs')
            now = time.monotonic_ns()
            if now < job['created_monotonic_ns'] or now >= job['deadline_monotonic_ns'] or (p.parent/'cancelled.json').exists():
                self.failed = True; raise ValueError('future, expired or cancelled render request')
            self.current = (p.parent, job)
            publish(p.parent/'lease.json', dict(worker_id=worker_id, claimed_monotonic_ns=now))
            return dict(job=job, binding=binding, remaining_sec=(job['deadline_monotonic_ns']-now)/1e9)

    def result(self, worker_id, reply, failure=False, transport_timing=None):
        with self.lock:
            self.check_worker(worker_id)
            if self.current is None: raise ValueError('duplicate/unclaimed frame result')
            path, job = self.current
            if identity(reply) != identity(job) or reply.get('worker_id') != worker_id:
                raise ValueError('render result identity differs')
            validation_started = time.monotonic_ns()
            if failure:
                if not isinstance(reply.get('error'), str) or not 0 < len(reply['error']) <= 2000:
                    raise ValueError('bounded renderer error required')
            else: validate_metadata(reply, job, worker_id)
            now = time.monotonic_ns()
            if now >= job['deadline_monotonic_ns'] or (path/'cancelled.json').exists():
                self.failed = True; self.current = None
                self.emit('late_result_rejected', **identity(job))
                return dict(accepted=False, reason='original_deadline_or_cancellation')
            publish(path/('failure.json' if failure else 'response.json'), reply)
            written = time.monotonic_ns()
            if not failure:
                try:
                    # publish() stores this exact JSON plus LF. The isolated owner
                    # hashes the bytes it actually reads after full pixel checks.
                    response_sha256 = sha(dumps(reply)+b'\n')
                    wait_validated_receipt(path, job, worker_id, reply, response_sha256, now)
                except (ValueError, TimeoutError, OSError) as exc:
                    self.failed = True; self.current = None
                    self.emit('consumer_ack_rejected', **identity(job), reason=str(exc))
                    return dict(accepted=False, reason='consumer_validation_or_original_deadline')
            acknowledged = time.monotonic_ns()
            self.current = None; self.index += 1
            self.emit('render_failed' if failure else 'render_delivered', **identity(job),
                ubuntu_roundtrip_sec=(now-job['created_monotonic_ns'])/1e9,
                broker_validate_sec=(now-validation_started)/1e9, broker_write_sec=(written-now)/1e9,
                consumer_ack_wait_sec=(acknowledged-written)/1e9,
                transport_timing=transport_timing)
            if failure: self.failed = True
            return dict(accepted=not failure)

    def close(self):
        with self.lock:
            self.closed = True
            status = dict(status='stopped', session_id=self.session['session_id'])
            atom(self.output/'worker_status.json', status)
            if self.root.exists() and self.root.resolve(strict=True) == self.root.absolute():
                atom(self.root/'worker_status.json', status)
            atom(self.output/'results.json', dict(frames_received=self.index, failed=self.failed,
                worker_registered=bool(self.worker), physical_steps=0, complete_task_trials=0))
            self.events.close()


def write_http_reply(handler, value, code=200, *, close=False):
    raw = value if isinstance(value, bytes) else dumps(value)
    handler.send_response(code); handler.send_header('Content-Length', str(len(raw)))
    handler.send_header('Content-Type', 'application/octet-stream' if isinstance(value, bytes) else 'application/json')
    handler.send_header('Cache-Control', 'no-store')
    if close:
        handler.send_header('Connection', 'close')
        handler.close_connection = True
    handler.end_headers(); handler.wfile.write(raw)


def discovery_session(session):
    from .render_wire_v2 import capture_budget_sec
    capture_budget_sec(session, 0)
    result={k: session[k] for k in ('session_id','worker_files','max_frames','lifetime_sec')}
    if 'transport_policy' in session:
        result.update({k: session[k] for k in ('purpose','task_clock_mode','transport_policy')})
    return result


def handler_type(store, session, access, descriptor, archive, stop, trace):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'
        def log_message(self, *_): pass  # No bearer/request-body logging.
        def reply(self, value, code=200, *, close=False):
            return traced_call(getattr(self, 'phase_trace', None), 'response_write',
                lambda: write_http_reply(self, value, code, close=close))
        def dispatch(self):
            self.phase_trace = None
            try:
                if stop.is_set() or time.monotonic() >= store.deadline: raise ValueError('activation closed')
                # Inert public code only, restricted to the explicit Windows peer.
                if self.command == 'GET' and self.path in ('/render-kit.json', '/render-kit.zip'):
                    self.reply(descriptor if self.path.endswith('.json') else archive); return
                if not authorized(self.client_address[0], self.headers.get('Authorization'), access):
                    self.close_connection = True; self.reply(dict(error='authenticated Windows renderer required'), 401); return
                self.phase_trace = trace.request(self.path, store.current)
                worker = self.headers.get('X-Worker-Id')
                if self.command == 'GET':
                    if self.path == '/session':
                        # Discovery precedes potentially cold native OpenGL
                        # initialization. Explicitly end this idle connection
                        # so the unchanged client opens a fresh pinned TLS
                        # connection for its first registration, without retry.
                        self.reply(discovery_session(session), close=True)
                    elif self.path == '/next':
                        value = traced_call(self.phase_trace, 'next_job',
                            lambda: store.next_job(worker, wait_sec=.030))
                        if self.phase_trace is not None: self.phase_trace.next_result(value)
                        # Local rendering may outlast the socket's five-second
                        # idle timeout in this explicit functional policy. End
                        # only a real job handoff; the unchanged pinned client
                        # opens a new connection for its single result submit.
                        close_for_render = bool(value and 'job' in value
                            and session.get('transport_policy', {}).get('name')
                                == 'source_time_functional_30s_v1')
                        self.reply(value, close=close_for_render)
                    elif self.path == '/scene':
                        # Native scene/renderer initialization is local work
                        # after this download; do not leave a five-second idle
                        # connection for the first result to reuse.
                        self.reply(store.scene(worker), close=True)
                    else: self.reply(dict(error='data route only'), 404)
                elif self.command == 'POST' and self.path in ('/register', '/result', '/failure'):
                    size = int(self.headers.get('Content-Length', '0'))
                    if self.headers.get('Transfer-Encoding') or not 0 < size <= MAX_BYTES:
                        self.close_connection = True; self.reply(dict(error='bounded body required'), 413); return
                    receive_started = time.monotonic_ns()
                    raw = traced_call(self.phase_trace, 'body_read',
                        lambda: self.rfile.read(size), declared_bytes=size)
                    received = time.monotonic_ns()
                    if len(raw) != size: raise ValueError('truncated body')
                    value = traced_call(self.phase_trace, 'body_parse', lambda: loads(raw))
                    parsed = time.monotonic_ns()
                    self.reply(traced_call(self.phase_trace, 'store_register',
                                   lambda: store.register(value)) if self.path == '/register' else
                               traced_call(self.phase_trace, 'store_result',
                                   lambda: store.result(worker, value, failure=self.path == '/failure',
                                       transport_timing=dict(body_read_sec=(received-receive_started)/1e9,
                                           json_parse_sec=(parsed-received)/1e9, body_bytes=size))))
                else: self.close_connection = True; self.reply(dict(error='no control endpoint'), 405)
            except (ValueError, KeyError, TypeError, OSError) as exc:
                if self.phase_trace is not None: self.phase_trace.exception(exc)
                self.close_connection = True
                try: self.reply(dict(error=type(exc).__name__+': '+str(exc)), 400)
                except OSError: pass
            finally:
                if self.phase_trace is not None: self.phase_trace.finish()
        do_GET = dispatch; do_POST = dispatch; do_PUT = dispatch; do_DELETE = dispatch
    return Handler


def serve(args):
    from .display_relay import deny_outbound
    if (os.environ.get('SIMULATION_RENDER_BROKER') != '1'
            or os.environ['RENDER_HOST_MNT'] == os.readlink('/proc/self/ns/mnt')):
        raise RuntimeError('private mount/device namespace required')
    session = load_session(args.session); access, cert, key = load_access(args.access)
    descriptor = (args.bundle/'render-kit.json').read_bytes()
    archive = (args.bundle/'render-kit.zip').read_bytes(); kit = loads(descriptor)
    if sha(archive) != kit['bundle_sha256'] or kit['files'] != session['worker_files']:
        raise ValueError('review kit source identity differs')
    store = Store(session, args.output); denied = deny_outbound()
    trace = HttpPhaseTrace(args.output, enabled=args.http_phase_trace)
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER); context.minimum_version = ssl.TLSVersion.TLSv1_2
    context.load_cert_chain(str(cert), str(key)); stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM): signal.signal(sig, lambda *_: stop.set())
    class Server(ThreadingHTTPServer):
        daemon_threads = True
        def server_bind(self):
            socketserver.TCPServer.server_bind(self); self.server_name = args.listen; self.server_port = 8770
        def get_request(self):
            conn, address = super().get_request(); conn.settimeout(5.)
            if address[0] != access['allowed_peer']:
                conn.close(); raise OSError('Windows peer only')
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            try: return context.wrap_socket(conn, server_side=True), address
            except BaseException: conn.close(); raise
    Handler = handler_type(store, session, access, descriptor, archive, stop, trace)
    try:
        with Server((args.listen, 8770), Handler) as server:
            server.timeout = .25
            atom(args.output/'ready.json', dict(session_id=session['session_id'], started_utc_ns=time.time_ns(),
                lifetime_sec=session['lifetime_sec'], port=8770, outbound_denied=list(denied), physical_steps=0))
            while not stop.is_set() and time.monotonic() < store.deadline: server.handle_request()
    finally:
        try: store.close()
        finally: trace.close()


def main():
    from .isolation import WORKSPACE, _storage
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('operation', choices=('plan', 'run', 'serve'), default='plan', nargs='?')
    for name in ('session', 'access', 'bundle', 'output'): p.add_argument('--'+name, type=Path, required=True)
    p.add_argument('--listen', default='192.168.26.129')
    p.add_argument('--http-phase-trace', action='store_true',
        help='opt-in bounded HTTP phase evidence; no request bodies or headers')
    args = p.parse_args()
    if args.listen != '192.168.26.129': raise ValueError('dedicated simulation host only')
    if args.operation == 'serve': serve(args); return
    session = load_session(args.session); load_access(args.access)
    storage, binding = _storage(args.output, 'ssd')
    if args.output.resolve() != args.session.resolve().parent/'broker': raise ValueError('session-owned broker required')
    producer_root = Path(session['physics_output']).parent.parent.resolve(strict=True)
    storage.validate(producer_root, expected=binding)
    if args.operation == 'plan': print(dumps(dict(session=session['session_id'], port=8770)).decode()); return
    args.output.mkdir(); (args.output/'empty').mkdir(); atom(args.output/'storage_binding.json', binding)
    command = ['/usr/bin/bwrap', '--die-with-parent', '--new-session', '--unshare-user', '--unshare-pid',
        '--unshare-ipc', '--unshare-uts', '--cap-drop', 'ALL', '--ro-bind', '/', '/', '--dev', '/dev',
        '--proc', '/proc', '--tmpfs', '/tmp', '--tmpfs', '/var/tmp',
        '--ro-bind', str(args.output/'empty'), '/run', '--ro-bind', str(args.output/'empty'), '/sys',
        '--bind', str(args.output), str(args.output), '--bind', str(producer_root), str(producer_root),
        '--chdir', str(WORKSPACE), '/usr/bin/python3', '-B', '-s', '-m', 'simulation_validation.render_broker', 'serve',
        '--session', str(args.session), '--access', str(args.access), '--bundle', str(args.bundle), '--output', str(args.output)]
    if args.http_phase_trace: command.append('--http-phase-trace')
    env = dict(PATH='/usr/bin:/bin', LANG='C.UTF-8', PYTHONPATH=str(WORKSPACE), PYTHONNOUSERSITE='1',
        SIMULATION_RENDER_BROKER='1', RENDER_HOST_MNT=os.readlink('/proc/self/ns/mnt'))
    atom(args.output/'command.json', dict(argv=command)); stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM): signal.signal(sig, lambda *_: stop.set())
    with (args.output/'stdout.log').open('x') as log:
        proc = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT)
        try:
            while proc.poll() is None and not stop.wait(.5): storage.validate(args.output, expected=binding)
        finally:
            if proc.poll() is None:
                proc.terminate()
                try: proc.wait(timeout=6)
                except subprocess.TimeoutExpired: proc.kill(); proc.wait()
    atom(args.output/'launcher_result.json', dict(returncode=proc.returncode))
    if proc.returncode: raise SystemExit(proc.returncode)


if __name__ == '__main__': main()
