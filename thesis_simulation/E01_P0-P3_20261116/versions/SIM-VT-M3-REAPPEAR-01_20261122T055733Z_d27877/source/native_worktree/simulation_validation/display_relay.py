"""Finite-route display relay. Read-only GETs; no outbound connections or ROS."""
import argparse
import ctypes
import errno
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
import json
from pathlib import Path
import socketserver
import threading
import time

from .publication import PublicationReader, read_state, validate_state


def display_freshness(state, *, now_monotonic_ns, now_wall_ns, state_mtime_ns):
    """Display diagnostics only; never refresh or rewrite a recorded state.

    A producer monotonic timestamp is not portable across an Ubuntu reboot.
    File age additionally prevents an old live snapshot from appearing active
    when the new boot's monotonic counter eventually passes the old value.
    Static inspections have no live freshness claim at all.
    """
    file_age = (now_wall_ns - state_mtime_ns) / 1e9
    producer = state.get('producer_monotonic_ns')
    if state.get('mode') == 'static_model_inspection':
        age, clock_status = None, 'static_snapshot_not_freshness_scored'
    elif type(producer) is not int or producer < 0 or producer > now_monotonic_ns:
        age, clock_status = None, 'producer_clock_not_comparable'
    else:
        age = (now_monotonic_ns - producer) / 1e9
        clock_status = 'monotonic_age_with_file_age_check'
    active = (state.get('mode') == 'live_mj_step' and age is not None
              and 0. <= age < 2. and 0. <= file_age < 2.)
    return dict(physics_active=active, state_age_sec=age,
                state_file_age_sec=file_age, state_clock_status=clock_status)


def deny_outbound():
    libc=ctypes.CDLL(None,use_errno=True)
    if libc.prctl(38,1,0,0,0)!=0:raise RuntimeError('no_new_privs unavailable')
    lib=ctypes.CDLL('libseccomp.so.2',use_errno=True)
    lib.seccomp_init.argtypes=[ctypes.c_uint32];lib.seccomp_init.restype=ctypes.c_void_p
    lib.seccomp_syscall_resolve_name.argtypes=[ctypes.c_char_p];lib.seccomp_syscall_resolve_name.restype=ctypes.c_int
    lib.seccomp_rule_add.argtypes=[ctypes.c_void_p,ctypes.c_uint32,ctypes.c_int,ctypes.c_uint]
    lib.seccomp_load.argtypes=[ctypes.c_void_p];lib.seccomp_release.argtypes=[ctypes.c_void_p]
    context=lib.seccomp_init(0x7fff0000)
    if not context:raise RuntimeError('seccomp init failed')
    denied=('connect','setns','unshare','mount','umount2','ptrace','process_vm_writev','bpf','io_uring_setup')
    try:
        for name in denied:
            number=lib.seccomp_syscall_resolve_name(name.encode())
            if number>=0 and lib.seccomp_rule_add(context,0x50000|errno.EPERM,number,0)!=0:
                raise RuntimeError('seccomp rule failed: '+name)
        if lib.seccomp_load(context)!=0:raise RuntimeError('seccomp load failed')
    finally:lib.seccomp_release(context)
    return denied


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--listen',default='127.0.0.1')
    parser.add_argument('--port',type=int,default=8766)
    parser.add_argument('--bundle',type=Path)
    parser.add_argument('--state',type=Path)
    parser.add_argument('--manifest',type=Path)
    parser.add_argument('--publication-pointer',type=Path)
    parser.add_argument('--publication-root',type=Path)
    parser.add_argument('--ready',type=Path,required=True)
    parser.add_argument('--viewer-upgrade-manifest',type=Path)
    args=parser.parse_args()
    reader=None;legacy=None
    if args.publication_pointer:
        if not args.publication_root or any((args.bundle,args.state,args.manifest)):
            raise ValueError('publication pointer/root cannot be mixed with legacy paths')
        reader=PublicationReader(args.publication_pointer,args.publication_root)
    else:
        if not all((args.bundle,args.state,args.manifest)):raise ValueError('explicit display inputs required')
        legacy=dict(archive=args.bundle.read_bytes(),manifest_raw=args.manifest.read_bytes(),
            manifest=json.loads(args.manifest.read_text()),state_path=args.state)
    upgrade=None
    if args.viewer_upgrade_manifest:
        if not args.publication_root:raise ValueError('upgrade requires a confined publication root')
        from .viewer_upgrade import load_upgrade
        upgrade=load_upgrade(args.viewer_upgrade_manifest,args.publication_root)
    routes=['/','/health.json','/manifest.json','/state.json','/viewer.zip']
    if upgrade:routes+=['/viewer-upgrade.json','/viewer-upgrade.zip']
    if args.ready.exists():raise ValueError('new relay receipt required')
    denied=deny_outbound()
    access_lock=threading.Lock()
    state_access={}
    class Server(ThreadingHTTPServer):
        def server_bind(self):
            socketserver.TCPServer.server_bind(self)
            self.server_name=args.listen;self.server_port=args.port
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,format,*a):
            print(json.dumps(dict(utc_ns=time.time_ns(),peer=self.client_address[0],
                                  message=format%a)),flush=True)
        def log_request(self,code='-',size='-'):
            # State polling is high frequency. Retain one real request per peer
            # per five seconds, with its suppressed count, instead of hiding
            # all successful polls. This is HTTP evidence, never physics time.
            suppressed=0
            if self.path=='/state.json' and str(code)=='200':
                peer=self.client_address[0];now=time.monotonic()
                with access_lock:
                    last,count=state_access.get(peer,(-float('inf'),0))
                    if now-last<5.:
                        state_access[peer]=(last,count+1);return
                    suppressed=count
                    state_access[peer]=(now,0)
            print(json.dumps(dict(utc_ns=time.time_ns(),peer=self.client_address[0],
                                  method=self.command,path=self.path,status=code,bytes=size,
                                  suppressed_state_requests=suppressed)),flush=True)
        def do_POST(self):self.send_error(405,'Display-only GET endpoint')
        do_PUT=do_POST;do_DELETE=do_POST;do_PATCH=do_POST
        def do_GET(self):
            if self.path not in routes:
                self.send_error(404);return
            if upgrade and self.path in ('/viewer-upgrade.json','/viewer-upgrade.zip'):
                body=upgrade[0] if self.path.endswith('.json') else upgrade[1]
                self.send_response(200)
                self.send_header('Content-Type','application/json' if self.path.endswith('.json') else 'application/zip')
                self.send_header('Content-Length',str(len(body)));self.send_header('Cache-Control','no-store')
                self.send_header('X-Content-Type-Options','nosniff')
                self.send_header('X-Viewer-Upgrade-SHA256',upgrade[2]['bundle_sha256']);self.end_headers()
                try:self.wfile.write(body)
                except (BrokenPipeError,ConnectionResetError):pass
                return
            try:
                generation=reader.get() if reader else legacy
                manifest=generation['manifest'];etag='"'+manifest['run_id']+'"'
                if self.headers.get('If-Match') not in (None,'*',etag):
                    self.send_error(412,'Display generation changed; fetch manifest again');return
                state_raw,state=read_state(generation)
            except (OSError,ValueError,KeyError,TypeError):
                self.send_error(503,'No complete matching display generation');return
            if self.path=='/viewer.zip':body=generation['archive'];kind='application/zip'
            elif self.path=='/manifest.json':body=generation['manifest_raw'];kind='application/json'
            elif self.path=='/health.json':
                freshness=display_freshness(state,now_monotonic_ns=time.monotonic_ns(),
                    now_wall_ns=time.time_ns(),state_mtime_ns=generation['state_path'].stat().st_mtime_ns)
                body=json.dumps(dict(schema=1,ready=True,role='read_only_display_relay',run_id=manifest['run_id'],
                    latest_state_exists=True,hardware_access=False,outbound_connections=False,
                    state_mode=state.get('mode'),**freshness)).encode();kind='application/json'
            elif self.path=='/state.json':
                body=state_raw;kind='application/json'
            elif self.path=='/':
                body=Path(__file__).with_name('display_dashboard.html').read_bytes();kind='text/html; charset=utf-8'
            else:self.send_error(404);return
            self.send_response(200);self.send_header('Content-Type',kind)
            self.send_header('Content-Length',str(len(body)));self.send_header('Cache-Control','no-store')
            self.send_header('X-Run-ID',manifest['run_id']);self.send_header('ETag',etag)
            self.send_header('X-Content-Type-Options','nosniff');self.end_headers()
            try:self.wfile.write(body)
            except (BrokenPipeError,ConnectionResetError):pass
    with Server((args.listen,args.port),Handler) as server:
        args.ready.write_text(json.dumps(dict(listen=args.listen,port=args.port,
            run_id=legacy['manifest']['run_id'] if legacy else None,
            publication_pointer=str(args.publication_pointer) if reader else None,
            allowed_routes=routes,
            outbound_denied=list(denied),hardware_access=False,started_ns=time.time_ns()),indent=2))
        print('READY_DISPLAY_RELAY http://%s:%d'%(args.listen,args.port),flush=True)
        server.serve_forever()


if __name__=='__main__':main()
