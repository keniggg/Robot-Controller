"""Finite GET-only renderer review kit delivery; cannot create or accept a render session."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import os
from pathlib import Path
import signal
import socketserver
import ssl
import subprocess
import threading
import time
import zipfile
import io

from .evidence import reference, write_new
from .gpu_probe_delivery import authorized, load_access
from .gpu_wire import dumps, loads, sha
from .isolation import WORKSPACE, _storage


def artifacts(root):
    root = Path(root).resolve(strict=True)
    descriptor = (root/'render-kit.json').read_bytes(); info = loads(descriptor)
    if (info.get('schema') != 1 or info.get('kind') != 'explicit_local_windows_rgbd_renderer_review'
            or info.get('auto_execute') is not False or info.get('bundle_name') != 'render-kit.zip'
            or type(info.get('bundle_bytes')) is not int or not 0 < info['bundle_bytes'] < 32*1024**2):
        raise ValueError('bounded inert renderer review kit required')
    path = root/'render-kit.zip'
    if path.is_symlink() or path.stat().st_size != info['bundle_bytes']:
        raise ValueError('review archive source identity differs')
    archive = path.read_bytes()
    if sha(archive) != info['bundle_sha256']: raise ValueError('review archive hash differs')
    with zipfile.ZipFile(io.BytesIO(archive)) as z:
        actual = {n:sha(z.read(n)) for n in z.namelist() if n.endswith('.py')}
        if actual != info['files'] or len(z.namelist()) != len(set(z.namelist())):
            raise ValueError('reviewed Python source set differs')
    return descriptor, archive, info


def serve(args):
    from .display_relay import deny_outbound
    if (os.environ.get('RENDER_KIT_DELIVERY') != '1'
            or os.environ['RENDER_KIT_HOST_MNT'] == os.readlink('/proc/self/ns/mnt')):
        raise RuntimeError('private devices and mounts required')
    descriptor, archive, info = artifacts(args.bundle)
    access, cert, key = load_access(args.access); denied = deny_outbound()
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER); context.minimum_version = ssl.TLSVersion.TLSv1_2
    context.load_cert_chain(str(cert), str(key)); stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM): signal.signal(sig, lambda *_: stop.set())
    deadline = time.monotonic() + args.lifetime_sec
    health = dumps(dict(role='renderer_review_kit_only', render_session_available=False,
                        automatic_execution=False, physical_steps=0, bundle_sha256=info['bundle_sha256']))
    routes = {'/render-kit.json':descriptor, '/render-kit.zip':archive, '/health.json':health}
    class Server(ThreadingHTTPServer):
        daemon_threads = True
        def server_bind(self):
            socketserver.TCPServer.server_bind(self); self.server_name = args.listen; self.server_port = 8770
        def get_request(self):
            conn, address = super().get_request(); conn.settimeout(5.)
            if address[0] != access['allowed_peer']:
                conn.close(); raise OSError('Windows review peer only')
            try: return context.wrap_socket(conn, server_side=True), address
            except BaseException: conn.close(); raise
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_): pass
        def reply(self, code, raw):
            self.send_response(code); self.send_header('Content-Length', str(len(raw)))
            self.send_header('Content-Type','application/octet-stream'); self.send_header('Cache-Control','no-store')
            self.end_headers(); self.wfile.write(raw)
        def do_GET(self):
            if not authorized(self.client_address[0], self.headers.get('Authorization'), access):
                self.reply(401, b'authenticated Windows download required'); return
            if stop.is_set() or time.monotonic() >= deadline:
                self.reply(503, b'review delivery closed'); return
            if self.path == '/session':
                # Existing watcher stays idle: no new failed-session directory.
                self.reply(503, b'review kit only; no render activation'); return
            if self.path not in routes: self.reply(404, b'review artifact route only'); return
            self.reply(200, routes[self.path])
        def do_POST(self): self.reply(405, b'GET-only review delivery')
        do_PUT = do_POST; do_PATCH = do_POST; do_DELETE = do_POST; do_CONNECT = do_POST
    try:
        with Server((args.listen,8770), Handler) as server:
            server.timeout = .25
            write_new(args.output/'ready.json', dict(port=8770, started_utc_ns=time.time_ns(),
                lifetime_sec=args.lifetime_sec, routes=list(routes), tls_required=True, bearer_required=True,
                allowed_peer=access['allowed_peer'], outbound_denied=list(denied), physical_steps=0,
                render_session_available=False, bundle_sha256=info['bundle_sha256']))
            while not stop.is_set() and time.monotonic() < deadline: server.handle_request()
    finally:
        write_new(args.output/'stopped.json', dict(operator_stopped=stop.is_set(),
                  expired=time.monotonic()>=deadline, render_sessions=0, physical_steps=0))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('operation', choices=('plan','run','serve'), default='plan', nargs='?')
    for name in ('bundle','output','access'): p.add_argument('--'+name,type=Path,required=True)
    p.add_argument('--listen',default='192.168.26.129'); p.add_argument('--lifetime-sec',type=float,default=1800.)
    args = p.parse_args()
    if args.listen != '192.168.26.129' or not 0 < args.lifetime_sec <= 1800:
        raise ValueError('fixed simulation endpoint and finite review lifetime required')
    if args.operation == 'serve': serve(args); return
    _, _, info = artifacts(args.bundle); load_access(args.access)
    storage, binding = _storage(args.output, 'ssd'); storage.validate(args.bundle, expected=binding)
    if args.operation == 'plan':
        print(dumps(dict(port=8770, bundle_sha256=info['bundle_sha256'], render_sessions=0)).decode()); return
    args.output.mkdir(); (args.output/'empty').mkdir()
    write_new(args.output/'storage_binding.json', binding)
    command = ['/usr/bin/bwrap','--die-with-parent','--new-session','--unshare-user','--unshare-pid',
        '--unshare-ipc','--unshare-uts','--cap-drop','ALL','--ro-bind','/','/','--dev','/dev',
        '--proc','/proc','--tmpfs','/tmp','--tmpfs','/var/tmp','--ro-bind',str(args.output/'empty'),'/run',
        '--ro-bind',str(args.output/'empty'),'/sys','--bind',str(args.output),str(args.output),
        '--chdir',str(WORKSPACE),'/usr/bin/python3','-B','-s','-m','simulation_validation.render_kit_delivery',
        'serve','--bundle',str(args.bundle),'--output',str(args.output),'--access',str(args.access),
        '--lifetime-sec',str(args.lifetime_sec)]
    write_new(args.output/'command.json',dict(argv=command, descriptor=reference(args.bundle/'render-kit.json')))
    env=dict(PATH='/usr/bin:/bin',LANG='C.UTF-8',PYTHONPATH=str(WORKSPACE),PYTHONNOUSERSITE='1',
             RENDER_KIT_DELIVERY='1',RENDER_KIT_HOST_MNT=os.readlink('/proc/self/ns/mnt'))
    stop=threading.Event()
    for sig in (signal.SIGINT,signal.SIGTERM): signal.signal(sig,lambda *_:stop.set())
    with (args.output/'stdout.log').open('x') as log:
        proc=subprocess.Popen(command,env=env,stdout=log,stderr=subprocess.STDOUT)
        try:
            while proc.poll() is None and not stop.wait(.5): storage.validate(args.output,expected=binding)
        finally:
            if proc.poll() is None:
                proc.terminate()
                try:proc.wait(timeout=6)
                except subprocess.TimeoutExpired:proc.kill();proc.wait()
    write_new(args.output/'launcher_result.json',dict(returncode=proc.returncode))
    if proc.returncode:raise SystemExit(proc.returncode)


if __name__ == '__main__': main()
