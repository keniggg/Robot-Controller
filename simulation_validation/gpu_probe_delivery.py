"""Separate finite GET-only delivery, leaving port 8766 and its viewer untouched."""
import argparse
import hashlib
import hmac
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
import json
import os
from pathlib import Path
import signal
import socketserver
import ssl
import subprocess
import sys
import time

from .evidence import reference,write_new
from .isolation import WORKSPACE,_storage


def load_access(path):
    path=Path(path).resolve(strict=True)
    if path.stat().st_mode & 0o077:raise ValueError('private access file must be owner-only')
    value=json.loads(path.read_bytes())
    token=value.get('bearer_token','')
    if (value.get('schema')!=1 or value.get('allowed_peer')!='192.168.26.1'
            or len(token)!=64 or any(c not in '0123456789abcdef' for c in token)):
        raise ValueError('explicit Windows-only peer and random token required')
    cert=path.parent/'certificate.pem';key=path.parent/'private-key.pem'
    if key.stat().st_mode&0o077:raise ValueError('TLS private key must be owner-only')
    der=ssl.PEM_cert_to_DER_cert(cert.read_text())
    if hashlib.sha256(der).hexdigest()!=value['certificate_sha256']:
        raise ValueError('pinned TLS identity differs')
    return value,cert,key


def authorized(peer,header,access):
    return (peer==access['allowed_peer'] and isinstance(header,str)
        and hmac.compare_digest(header,'Bearer '+access['bearer_token']))


def load_artifacts(root):
    root=Path(root).resolve(strict=True);descriptor=root/'gpu-check.json'
    raw=descriptor.read_bytes();info=json.loads(raw)
    if (info.get('schema')!=1 or info.get('kind')!='explicit_WSL_CUDA_probe_delivery'
            or info.get('auto_execute') is not False or info.get('bundle_name')!='gpu-check.zip'
            or type(info.get('bundle_bytes')) is not int or not 0<info['bundle_bytes']<32*1024**2):
        raise ValueError('unrecognized bounded delivery')
    archive=root/'gpu-check.zip'
    if archive.is_symlink() or archive.stat().st_size!=info['bundle_bytes']:
        raise ValueError('archive path/size differs')
    data=archive.read_bytes()
    if hashlib.sha256(data).hexdigest()!=info['bundle_sha256']:raise ValueError('archive digest differs')
    return raw,data,info


def serve(args):
    from .display_relay import deny_outbound
    raw,data,info=load_artifacts(args.bundle)
    access,cert,key=load_access(args.access)
    if (os.environ.get('GPU_PROBE_DELIVERY_SANDBOX')!='1'
            or os.environ['GPU_PROBE_HOST_MOUNT_NS']==os.readlink('/proc/self/ns/mnt')):
        raise RuntimeError('private mount/device namespace required')
    denied=deny_outbound()
    context=ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.minimum_version=ssl.TLSVersion.TLSv1_2
    context.load_cert_chain(str(cert),str(key))
    deadline=time.monotonic()+args.lifetime_sec
    stopped=False
    def stop(signum,frame):
        nonlocal stopped
        stopped=True
    signal.signal(signal.SIGTERM,stop);signal.signal(signal.SIGINT,stop)
    health=json.dumps(dict(schema=1,role='GET_only_CUDA_probe_artifact_delivery',
        cuda_tested=False,physics_active=False,automatic_execution=False,
        bundle_sha256=info['bundle_sha256'])).encode()
    routes={'/gpu-check.json':(raw,'application/json'),'/gpu-check.zip':(data,'application/zip'),
        '/health.json':(health,'application/json')}
    class Server(ThreadingHTTPServer):
        daemon_threads=True
        def server_bind(self):
            socketserver.TCPServer.server_bind(self)
            self.server_name=args.listen;self.server_port=args.port
        def get_request(self):
            connection,address=super().get_request()
            connection.settimeout(5.)
            if address[0]!=access['allowed_peer']:
                connection.close();raise OSError('peer not allowed')
            try:return context.wrap_socket(connection,server_side=True),address
            except BaseException:connection.close();raise
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,fmt,*values):
            print(json.dumps(dict(utc_ns=time.time_ns(),peer=self.client_address[0],message=fmt%values)),flush=True)
        def do_POST(self):self.send_error(405,'GET-only artifact delivery')
        do_PUT=do_POST;do_PATCH=do_POST;do_DELETE=do_POST;do_CONNECT=do_POST
        def do_GET(self):
            if not authorized(self.client_address[0],self.headers.get('Authorization'),access):
                self.send_error(401,'Authenticated Windows download required');return
            if self.path not in routes:self.send_error(404);return
            body,kind=routes[self.path];self.send_response(200)
            self.send_header('Content-Type',kind);self.send_header('Content-Length',str(len(body)))
            self.send_header('Cache-Control','no-store');self.send_header('X-Content-Type-Options','nosniff')
            self.end_headers()
            try:self.wfile.write(body)
            except (BrokenPipeError,ConnectionResetError):pass
    with Server((args.listen,args.port),Handler) as server:
        server.timeout=.5
        write_new(args.output/'ready.json',dict(listen=args.listen,port=args.port,started_utc_ns=time.time_ns(),
            lifetime_sec=args.lifetime_sec,allowed_routes=list(routes),outbound_denied=list(denied),
            production_read_only=True,private_devices=True,bundle_sha256=info['bundle_sha256'],
            allowed_peer=access['allowed_peer'],bearer_required=True,tls_required=True,
            certificate_sha256=access['certificate_sha256']))
        print('READY_GPU_PROBE_DELIVERY',flush=True)
        while not stopped and time.monotonic()<deadline:server.handle_request()
    write_new(args.output/'stopped.json',dict(operator_stopped=stopped,expired=time.monotonic()>=deadline))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('operation',nargs='?',default='plan',choices=('plan','run','serve'))
    p.add_argument('--bundle',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--access',type=Path,required=True,help='owner-only token and pinned TLS credential descriptor')
    p.add_argument('--listen',default='192.168.26.129');p.add_argument('--port',type=int,default=8768)
    p.add_argument('--lifetime-sec',type=float,default=900.)
    args=p.parse_args()
    if not 0<args.lifetime_sec<=1800 or args.port in (8000,8001,8766) or not 1024<=args.port<=65535:
        raise ValueError('finite independent non-production delivery endpoint required')
    if args.operation=='serve':serve(args);return 0
    _,_,info=load_artifacts(args.bundle);storage,binding=_storage(args.output,'ssd')
    access,_,_=load_access(args.access)
    if storage.base not in args.bundle.resolve(strict=True).parents:
        raise ValueError('bundle must be on the verified SSD')
    plan=dict(schema=1,listen=args.listen,port=args.port,lifetime_sec=args.lifetime_sec,
        bundle=reference(args.bundle/'gpu-check.json'),storage_binding=binding,
        original_display_unchanged=True,auto_execute=False,physical_simulation=False,
        allowed_peer=access['allowed_peer'],bearer_required=True,tls_required=True,
        certificate_sha256=access['certificate_sha256'])
    if args.operation=='plan':print(json.dumps(plan,ensure_ascii=False,indent=2));return 0
    args.output.mkdir();(args.output/'empty').mkdir();write_new(args.output/'plan.json',plan)
    command=['/usr/bin/bwrap','--die-with-parent','--new-session','--unshare-user','--unshare-pid',
        '--unshare-ipc','--unshare-uts','--cap-drop','ALL','--ro-bind','/','/','--dev','/dev',
        '--proc','/proc','--tmpfs','/tmp','--tmpfs','/var/tmp','--ro-bind',str(args.output/'empty'),'/run',
        '--ro-bind',str(args.output/'empty'),'/sys','--bind',str(args.output),str(args.output),
        '--chdir',str(WORKSPACE),'/usr/bin/python3','-B','-s','-m','simulation_validation.gpu_probe_delivery','serve',
        '--bundle',str(args.bundle),'--output',str(args.output),'--listen',args.listen,'--port',str(args.port),
        '--lifetime-sec',str(args.lifetime_sec),'--access',str(args.access)]
    write_new(args.output/'command.json',dict(argv=command))
    stopped=False
    def stop(signum,frame):
        nonlocal stopped
        stopped=True
    signal.signal(signal.SIGTERM,stop);signal.signal(signal.SIGINT,stop)
    env=dict(PATH='/usr/bin:/bin',LANG='C.UTF-8',PYTHONPATH=str(WORKSPACE),PYTHONNOUSERSITE='1',
        GPU_PROBE_DELIVERY_SANDBOX='1',GPU_PROBE_HOST_MOUNT_NS=os.readlink('/proc/self/ns/mnt'))
    with (args.output/'stdout.log').open('x') as log:
        process=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,env=env)
        try:
            while process.poll() is None and not stopped:
                storage.validate(args.output,expected=binding);time.sleep(.5)
        finally:
            if process.poll() is None:
                process.terminate()
                try:process.wait(timeout=5.)
                except subprocess.TimeoutExpired:process.kill();process.wait()
    write_new(args.output/'launcher_result.json',dict(returncode=process.returncode,operator_stopped=stopped))
    return process.returncode


if __name__=='__main__':raise SystemExit(main())
