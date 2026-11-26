"""Bounded TLS prediction-data relay. Separate from the read-only 8766 viewer."""
import argparse
import base64
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import signal
import socketserver
import ssl
import subprocess
import threading
import time
import uuid

from .gpu_channel import load_session
from .gpu_probe_delivery import authorized, load_access
from .gpu_wire import MAX_BYTES, atom, dumps, identity, loads, sha, sha_file, validate_job, validate_reply
from .evidence import write_new, checked_path
from .isolation import WORKSPACE, _storage

EVIDENCE_NAMES = {
    'operator': 'results/cuda_operator_probe.json', 'results': 'results/results.json',
    'execution': 'results/execution.json', 'response': 'results/response.json',
    'report': 'GPU_CHECK_REPORT.md', 'build': 'build_provenance.log',
}


def deadline_budget(session_path, requested_sec, pause_request=None, now=None):
    """Extend only the data-service rendezvous to an explicit user pause deadline."""
    if not pause_request:
        if not 0<requested_sec<=1800:raise ValueError('default data-service lifetime is at most 1800 seconds')
        return float(requested_sec)
    now=time.time() if now is None else float(now)
    session=load_session(session_path)
    ref=session.get('pause_request')
    if not ref or checked_path(ref)!=Path(pause_request).resolve(strict=True):
        raise ValueError('pause request is not hash-bound to this session')
    request=loads(Path(pause_request).read_bytes())
    root=Path(request['experiment_root']).resolve(strict=True)
    if (Path(session_path).resolve().parent.parent!=root or request.get('duration_sec')!=7200
            or request.get('pause_reason')!='user_requested_2h_deadline'):
        raise ValueError('explicit two-hour user deadline and campaign ownership required')
    remaining=request['deadline_epoch_sec']-now
    if not 0<requested_sec<=7200 or not 0<remaining<=7200:
        raise ValueError('expired or unbounded user deadline')
    # Launch overhead may only shorten the service, never extend the user deadline.
    return min(float(requested_sec),remaining)


class Store:
    """One authenticated worker; immutable leases, no reissue or automatic inference retry."""
    def __init__(self, session_path, output):
        self.session = load_session(session_path)
        self.output = Path(output)
        self.root = Path(self.session['experiment_root'])
        self.lock = threading.RLock()
        self.worker = None
        self.claimed = {}
        self.completed = set()
        self.accepted = 0
        self.events = (self.output / 'events.jsonl').open('x', buffering=1)
        (self.output / 'cuda_qualification_evidence').mkdir()
        atom(self.output / 'worker_status.json', dict(session_id=self.session['session_id'],
             status='waiting_for_worker', received_monotonic_ns=time.monotonic_ns()))

    def event(self, kind, **values):
        self.events.write(dumps(dict(event=kind, utc_ns=time.time_ns(), monotonic_ns=time.monotonic_ns(), **values)).decode()+'\n')

    def register(self, report):
        with self.lock:
            if self.worker is not None:
                raise ValueError('worker already registered; replacement requires a new session')
            if (report.get('session_id') != self.session['session_id']
                    or report.get('runtime') != self.session['expected_runtime']
                    or report.get('network_all_cuda') is not True or report.get('cpu_fallback') is not False
                    or not report.get('network_syscalls_denied')):
                raise ValueError('CUDA runtime/source or isolation qualification differs')
            health = report['health']
            if (health.get('ok') is not True or health.get('loaded') is not True
                    or health.get('torch_cuda_available') is not True or health.get('protocol_version') != 3):
                raise ValueError('original loaded backend health is not ready v3')
            self.worker = dict(report, worker_id='worker-'+uuid.uuid4().hex)
            write_new(self.output / 'worker_registration.json', self.worker)
            self.touch()
            self.event('worker_registered', worker_id=self.worker['worker_id'], runtime=report['runtime'])
            return dict(worker_id=self.worker['worker_id'], max_predictions=self.session['max_predictions'])

    def touch(self):
        raw = dumps(self.worker['health'])
        atom(self.output / 'worker_status.json', dict(session_id=self.session['session_id'], status='ready',
             worker_id=self.worker['worker_id'], expected_runtime=self.worker['runtime'],
             health_b64=base64.b64encode(raw).decode(), health_sha256=sha(raw),
             received_monotonic_ns=time.monotonic_ns(), claimed=len(self.claimed), accepted=self.accepted))

    def require_worker(self, worker_id):
        if self.worker is None or worker_id != self.worker['worker_id']:
            raise ValueError('unregistered worker')

    def next_job(self, worker_id):
        with self.lock:
            self.require_worker(worker_id)
            self.touch()  # Worker polling, explicitly not physical progression.
            if len(self.claimed) >= self.session['max_predictions']:
                return dict(limit_reached=True)
            for path in sorted(self.root.glob('*/physics/gpu_requests/*/request.json')):
                if path.resolve(strict=True) != path.absolute() or path.is_symlink():
                    raise ValueError('symlink in GPU spool')
                job = loads(path.read_bytes())
                validate_job(job, self.session)
                if path.parent.name != job['job_id'] or job['worker_id'] != worker_id:
                    raise ValueError('request directory or worker differs')
                if job['job_id'] in self.claimed or (path.parent/'cancelled.json').exists():
                    continue
                remaining = (job['deadline_monotonic_ns']-time.monotonic_ns())/1e9
                if remaining <= 0:
                    if not (path.parent/'broker_expired.json').exists():
                        write_new(path.parent/'broker_expired.json', dict(reason='unclaimed_original_deadline_elapsed'))
                    continue
                if not 0 < (job['deadline_monotonic_ns']-job['created_monotonic_ns'])/1e9 <= 120:
                    raise ValueError('original timeout missing or unbounded')
                self.claimed[job['job_id']] = (path, job)
                lease = dict(worker_id=worker_id, claimed_monotonic_ns=time.monotonic_ns(), remaining_sec=remaining)
                write_new(path.parent/'lease.json', lease)
                self.event('request_claimed', **identity(job), queue_sec=(lease['claimed_monotonic_ns']-job['created_monotonic_ns'])/1e9)
                return dict(job=job, remaining_sec=remaining)
            return None

    def result(self, worker_id, reply):
        with self.lock:
            self.require_worker(worker_id)
            path, job = self.claimed[reply['job_id']]
            if identity(reply) != identity(job) or reply.get('worker_id') != worker_id:
                raise ValueError('result belongs to a different prediction')
            if job['job_id'] in self.completed:
                raise ValueError('duplicate result; inference will not be repeated')
            received = time.monotonic_ns()
            if reply.get('error'):
                if not isinstance(reply['error'], str) or len(reply['error'])>4000:
                    raise ValueError('bounded worker failure text required')
            else:
                validate_reply(reply, job, worker_id)
            write_new(path.parent/'received.json', dict(reply=reply, received_monotonic_ns=received,
                 ubuntu_end_to_end_sec=(received-job['created_monotonic_ns'])/1e9,
                 timing_note='same Ubuntu monotonic clock; no cross-host one-way latency claim'))
            self.completed.add(job['job_id'])
            if received >= job['deadline_monotonic_ns'] or (path.parent/'cancelled.json').exists():
                self.event('late_result_rejected', **identity(job))
                return dict(accepted=False, reason='expired_or_cancelled')
            atom(path.parent/'response.json', reply)
            self.accepted += 1
            self.touch()
            self.event('response_published', **identity(job), error=reply.get('error'))
            return dict(accepted=True)

    def evidence(self, value):
        if value.get('key') not in EVIDENCE_NAMES:
            raise ValueError('only six fixed qualification artifacts may be received')
        raw = base64.b64decode(value['data_b64'], validate=True)
        if len(raw) > 4*1024*1024 or sha(raw) != value['sha256']:
            raise ValueError('qualification artifact size/hash differs')
        root = self.output/'cuda_qualification_evidence'
        path = root/(value['key'] + '.raw')
        with self.lock:
            if path.exists():
                if path.read_bytes() != raw:
                    raise ValueError('immutable qualification evidence differs')
            else:
                with path.open('xb') as stream:
                    stream.write(raw)
                self.event('qualification_evidence_received', key=value['key'], sha256=sha(raw), bytes=len(raw))
        return dict(saved=True, sha256=sha(raw))

    def stop(self, reason):
        with self.lock:
            atom(self.output/'worker_status.json', dict(session_id=self.session['session_id'], status='stopped',
                 reason=reason, received_monotonic_ns=time.monotonic_ns()))
            write_new(self.output/'results.json', dict(session_id=self.session['session_id'],
                 worker_registered=self.worker is not None, claimed=len(self.claimed), accepted=self.accepted,
                 received=len(self.completed), reason=reason, physical_steps=0, complete_task_trials=0))


def load_delivery(root):
    root = Path(root)
    descriptor = (root/'gpu-link.json').read_bytes()
    meta = loads(descriptor)
    archive = (root/'gpu-link.zip').read_bytes()
    if meta['bundle_sha256'] != sha(archive) or meta['bundle_bytes'] != len(archive):
        raise ValueError('GPU worker package hash/size differs')
    return descriptor, archive


def serve(args):
    from .display_relay import deny_outbound
    if (os.environ.get('SIMULATION_GPU_BROKER')!='1' or
            os.environ['GPU_BROKER_HOST_MNT']==os.readlink('/proc/self/ns/mnt')):
        raise RuntimeError('private mount/device namespace required')
    access, cert, key = load_access(args.access)
    descriptor, archive = load_delivery(args.bundle)
    store = Store(args.session, args.output)
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.minimum_version = ssl.TLSVersion.TLSv1_2
    context.load_cert_chain(str(cert), str(key))
    denied = deny_outbound()
    stop = threading.Event()
    for signum in (signal.SIGTERM, signal.SIGINT):
        signal.signal(signum, lambda *_: stop.set())
    effective_lifetime=deadline_budget(args.session,args.lifetime_sec,args.pause_request)
    deadline = time.monotonic() + effective_lifetime
    class Server(ThreadingHTTPServer):
        daemon_threads = True
        def server_bind(self):
            socketserver.TCPServer.server_bind(self)
            self.server_name=args.listen;self.server_port=args.port
        def get_request(self):
            conn, address = super().get_request()
            conn.settimeout(5.)
            if address[0] != access['allowed_peer']:
                conn.close();raise OSError('Windows peer only')
            try:
                return context.wrap_socket(conn, server_side=True), address
            except BaseException:
                conn.close();raise
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *values):
            print(json.dumps(dict(peer=self.client_address[0], message=fmt%values)), flush=True)
        def reply(self, value, code=200, kind='application/json'):
            body = value if isinstance(value, bytes) else dumps(value)
            self.send_response(code);self.send_header('Content-Type',kind)
            self.send_header('Content-Length',str(len(body)));self.send_header('Cache-Control','no-store')
            self.send_header('X-Content-Type-Options','nosniff');self.end_headers()
            self.wfile.write(body)
        def handle_data(self):
            if not authorized(self.client_address[0], self.headers.get('Authorization'), access):
                self.reply(dict(error='authorized Windows sidecar required'),401);return
            if self.command == 'GET':
                if self.path == '/gpu-link.json':self.reply(descriptor)
                elif self.path == '/gpu-link.zip':self.reply(archive,kind='application/zip')
                elif self.path == '/status':
                    self.reply(dict(loads((args.output/'worker_status.json').read_bytes()),
                        service_remaining_sec=max(0.,deadline-time.monotonic()),
                        service_role='prediction_data_only_not_robot_control'))
                elif self.path == '/next':self.reply(store.next_job(self.headers.get('X-Worker-Id')))
                else:self.reply(dict(error='route not found'),404)
            elif self.command == 'POST':
                if self.path not in ('/register','/result','/evidence'):
                    self.reply(dict(error='no control endpoint'),404);return
                size=int(self.headers.get('Content-Length','0'))
                if not 0<size<=MAX_BYTES or self.headers.get('Transfer-Encoding'):
                    self.reply(dict(error='bounded body required'),413);return
                raw=self.rfile.read(size)
                if len(raw)!=size:raise ValueError('truncated body')
                value=loads(raw)
                if self.path=='/register':self.reply(store.register(value))
                elif self.path=='/result':self.reply(store.result(self.headers.get('X-Worker-Id'),value))
                else:self.reply(store.evidence(value))
            else:self.reply(dict(error='unsupported method'),405)
        def dispatch(self):
            try:self.handle_data()
            except (ValueError,KeyError,TypeError,FileNotFoundError) as exc:
                self.reply(dict(error=type(exc).__name__+': '+str(exc)),400)
            except (BrokenPipeError,ConnectionResetError):pass
        do_GET=dispatch;do_POST=dispatch;do_PUT=dispatch;do_DELETE=dispatch;do_PATCH=dispatch
    with Server((args.listen,args.port),Handler) as server:
        server.timeout=.5
        write_new(args.output/'ready.json',dict(session_id=store.session['session_id'],
             started_utc_ns=time.time_ns(),lifetime_sec=effective_lifetime,
             explicit_pause_request=str(args.pause_request) if args.pause_request else None,
             url='https://%s:%d'%(args.listen,args.port),tls_required=True,bearer_required=True,
             allowed_peer=access['allowed_peer'],outbound_denied=list(denied),
             port_8766_unchanged=True,role='prediction_data_only_not_robot_control'))
        print('READY_SIMULATION_CUDA_BROKER',flush=True)
        while not stop.is_set() and time.monotonic()<deadline:
            server.handle_request()
    store.stop('operator_stop' if stop.is_set() else 'bounded_lifetime_elapsed')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('operation',choices=('plan','run','serve'),nargs='?',default='plan')
    for name in ('session','access','bundle','output'):p.add_argument('--'+name,type=Path,required=True)
    p.add_argument('--listen',default='192.168.26.129');p.add_argument('--port',type=int,default=8769)
    p.add_argument('--lifetime-sec',type=float,default=1800)
    p.add_argument('--pause-request',type=Path,
        help='explicit hash-bound two-hour task deadline; original per-prediction timeout is unchanged')
    args=p.parse_args()
    if args.listen!='192.168.26.129' or args.port!=8769:
        raise ValueError('bounded dedicated simulation endpoint required')
    deadline_budget(args.session,args.lifetime_sec,args.pause_request)
    if args.operation=='serve':serve(args);return 0
    session=load_session(args.session);load_access(args.access);load_delivery(args.bundle)
    storage,binding=_storage(args.output,'ssd')
    if args.output.resolve()!=args.session.resolve().parent/'broker':
        raise ValueError('broker status location must match session')
    plan=dict(session_id=session['session_id'],storage_binding=binding,lifetime_sec=args.lifetime_sec,
              production_network=False,display_8766_unchanged=True,read_only_task_sources=True,
              source_manifest_sha256=session['source_manifest_sha256'])
    if args.operation=='plan':print(json.dumps(plan,indent=2));return 0
    args.output.mkdir();(args.output/'empty').mkdir();write_new(args.output/'plan.json',plan)
    command=['/usr/bin/bwrap','--die-with-parent','--new-session','--unshare-user','--unshare-pid',
        '--unshare-ipc','--unshare-uts','--cap-drop','ALL','--ro-bind','/','/','--dev','/dev',
        '--proc','/proc','--tmpfs','/tmp','--tmpfs','/var/tmp',
        '--ro-bind',str(args.output/'empty'),'/run','--ro-bind',str(args.output/'empty'),'/sys',
        '--bind',str(args.output),str(args.output),'--bind',session['experiment_root'],session['experiment_root'],
        '--chdir',str(WORKSPACE),'/usr/bin/python3','-B','-s','-m','simulation_validation.gpu_broker','serve',
        '--session',str(args.session),'--access',str(args.access),'--bundle',str(args.bundle),
        '--output',str(args.output),'--listen',args.listen,'--port',str(args.port),
        '--lifetime-sec',str(args.lifetime_sec)]
    if args.pause_request:command+=['--pause-request',str(args.pause_request)]
    write_new(args.output/'command.json',dict(argv=command))
    stop=threading.Event()
    for signum in (signal.SIGTERM,signal.SIGINT):signal.signal(signum,lambda *_:stop.set())
    env=dict(PATH='/usr/bin:/bin',LANG='C.UTF-8',PYTHONPATH=str(WORKSPACE),PYTHONNOUSERSITE='1',
             SIMULATION_GPU_BROKER='1',GPU_BROKER_HOST_MNT=os.readlink('/proc/self/ns/mnt'))
    with (args.output/'stdout.log').open('x') as log:
        proc=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,env=env)
        try:
            while proc.poll() is None and not stop.wait(.5):storage.validate(args.output,expected=binding)
        finally:
            if proc.poll() is None:
                proc.terminate()
                try:proc.wait(timeout=6.)
                except subprocess.TimeoutExpired:proc.kill();proc.wait()
    write_new(args.output/'launcher_result.json',dict(returncode=proc.returncode))
    return proc.returncode


if __name__=='__main__':raise SystemExit(main())
