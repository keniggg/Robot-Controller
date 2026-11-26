"""Reviewed Windows resident discovery; execute only locally pinned adapters.

The watcher has no inference lifetime: it waits for explicit Ubuntu activations.
Each activation still owns one <=1800s/32-request worker. Never retry an activation,
refresh a prediction stamp, install remote code, or touch the viewer/environment.
"""
import argparse
import base64
import http.client
import io
import math
import os
from pathlib import Path
import re
import ssl
import subprocess
import sys
import time
import zipfile

try:
    from .gpu_wire import atom, dumps, loads, sha, sha_file
    from .gpu_windows_bridge import PinnedClient
    from .gpu_wsl_worker import check_package
except ImportError:
    from gpu_wire import atom, dumps, loads, sha, sha_file
    from gpu_windows_bridge import PinnedClient
    from gpu_wsl_worker import check_package

CODE=('gpu_wire.py','gpu_wsl_worker.py','gpu_windows_bridge.py','gpu_windows_watch.py')
FILES=set(CODE)|{'README.txt','session_public.json'}
MAX_BUNDLE=512*1024


class Discovery(PinnedClient):
    def get(self, route):
        if route not in ('/gpu-link.json','/gpu-link.zip','/status'):
            raise ValueError('discovery is GET-only')
        conn=http.client.HTTPSConnection(self.endpoint.hostname,self.endpoint.port,
            context=self.context,timeout=5.)
        try:
            conn.connect()
            if sha(conn.sock.getpeercert(binary_form=True))!=self.access['certificate_sha256']:
                raise ssl.SSLError('pinned certificate differs before authentication')
            conn.request('GET',route,headers={'Authorization':'Bearer '+self.access['bearer_token']})
            response=conn.getresponse();raw=response.read(MAX_BUNDLE+1)
            if response.status!=200 or len(raw)>MAX_BUNDLE:
                raise ValueError('invalid bounded discovery response: HTTP '+str(response.status))
            return raw
        finally:conn.close()


def checked_activation(descriptor, archive, trusted):
    """Remote session data may change; every executable byte must already be installed."""
    baseline=check_package(trusted)
    expected=loads((trusted/'session_public.json').read_bytes())['expected_runtime']
    sid=descriptor.get('session_id','')
    if (not re.fullmatch(r'gpu-[a-f0-9]{32}',sid)
            or descriptor.get('schema')!=1
            or descriptor.get('kind')!='simulation_cuda_link_adapters_delivery'
            or descriptor.get('auto_execute') is not False
            or descriptor.get('viewer_modified') is not False
            or descriptor.get('weights_included') is not False
            or descriptor.get('physical_steps')!=0
            or not 0<len(archive)<=MAX_BUNDLE
            or len(archive)!=descriptor.get('bundle_bytes')
            or sha(archive)!=descriptor.get('bundle_sha256')
            or set(descriptor.get('files',{}))!=FILES):
        raise ValueError('unrecognized activation descriptor/identity/archive')
    for name in CODE:
        if descriptor['files'][name]!=baseline['files'].get(name):
            raise ValueError('LOCAL_REVIEW_REQUIRED: changed executable '+name)
    with zipfile.ZipFile(io.BytesIO(archive)) as z:
        infos=z.infolist()
        if (len(infos)!=len(FILES)+1 or {i.filename for i in infos}!=FILES|{'gpu_link_manifest.json'}
                or any(i.is_dir() or i.file_size>MAX_BUNDLE or (i.external_attr>>16)&0o170000==0o120000 for i in infos)
                or sum(i.file_size for i in infos)>MAX_BUNDLE):
            raise ValueError('archive paths/types/size are not the fixed reviewed file set')
        raw={i.filename:z.read(i) for i in infos}
    if sha(raw['gpu_link_manifest.json'])!=descriptor['manifest_sha256']:
        raise ValueError('manifest hash differs')
    manifest=loads(raw['gpu_link_manifest.json']);session=loads(raw['session_public.json'])
    if (manifest.get('kind')!='simulation_cuda_link_adapters' or manifest.get('auto_execute') is not False
            or manifest.get('session_id')!=sid or manifest.get('files')!=descriptor['files']
            or manifest.get('source_manifest_sha256')!=session.get('source_manifest_sha256')
            or session.get('schema')!=1 or session.get('kind')!='isolated_simulation_cuda_channel'
            or session.get('session_id')!=sid or session.get('expected_runtime')!=expected
            or session.get('max_predictions')!=32 or session.get('hardware_connected') is not False
            or session.get('cpu_fallback') is not False):
        raise ValueError('session/model/runtime contract differs')
    if any(sha(raw[name])!=digest for name,digest in manifest['files'].items()):
        raise ValueError('archive content hash differs')
    for name in CODE:
        # Execute locally trusted bytes, even after byte-for-byte remote verification.
        raw[name]=(trusted/name).read_bytes()
    return sid,raw


def remaining_lifetime(status, sid):
    seconds=status.get('service_remaining_sec')
    if (status.get('session_id')!=sid or status.get('status')!='waiting_for_worker'
            or status.get('service_role')!='prediction_data_only_not_robot_control'
            or type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<300):
        raise ValueError('activation is not available for a fresh bounded worker')
    return min(1800.,seconds-10.)


def wsl_prepare(distribution, root, sid, files):
    # This fixed locally reviewed program writes only a new child of the configured
    # WSL simulation directory. No command or path comes from the remote manifest.
    if not re.fullmatch(r'gpu-[a-f0-9]{32}',sid) or set(files)!=FILES|{'gpu_link_manifest.json'}:
        raise ValueError('fixed reviewed package and session required')
    script='''import sys,json,base64,hashlib,re
from pathlib import Path
p=json.load(sys.stdin);root=Path(sys.argv[1]);sid=p['id']
assert re.fullmatch(r'gpu-[a-f0-9]{32}',sid)
assert root.is_absolute() and str(root).startswith('/home/') and '..' not in root.parts
assert root.resolve()==root and '/simulation_validation_gpu/' in str(root)+'/'
root.mkdir(parents=True,exist_ok=True);target=root/sid;target.mkdir()
package=target/'package';package.mkdir()
for name,item in p['files'].items():
 assert '/' not in name and '\\\\' not in name and name not in ('.','..')
 raw=base64.b64decode(item['data'],validate=True)
 assert hashlib.sha256(raw).hexdigest()==item['sha256']
 path=package/name;path.write_bytes(raw)
 assert hashlib.sha256(path.read_bytes()).hexdigest()==item['sha256']
print(json.dumps({'package':str(package),'output':str(target/'results')}))
'''
    payload=dict(id=sid,files={n:dict(data=base64.b64encode(b).decode(),sha256=sha(b)) for n,b in files.items()})
    result=subprocess.run(['wsl.exe','--distribution',distribution,'--exec','/usr/bin/python3','-I','-c',script,root],
        input=dumps(payload),capture_output=True,timeout=60,check=True)
    return loads(result.stdout)


def run(args):
    if os.name!='nt':raise RuntimeError('Windows resident watcher only; no VMware worker fallback')
    trusted=Path(__file__).resolve().parent;check_package(trusted)
    client=Discovery(loads(args.access.read_bytes()))
    args.output.mkdir(parents=True,exist_ok=True)
    # Kernel-held lock releases on process death. Never kill another Python process.
    import msvcrt
    lock=(args.output/'instance.lock').open('a+b');lock.seek(0);lock.write(b'1');lock.flush();lock.seek(0)
    msvcrt.locking(lock.fileno(),msvcrt.LK_NBLCK,1)
    ledger=args.output/'attempted';ledger.mkdir(exist_ok=True)
    child=None;log=None;active=None
    try:
        while not (args.output/'stop.flag').exists():
            status=dict(schema=1,utc_ns=time.time_ns(),pid=os.getpid(),physical_steps=0,
                viewer_unchanged=True,remote_code_execution=False)
            if child is not None:
                code=child.poll()
                if code is None:
                    status.update(status='BOUNDED_WORKER_RUNNING',session_id=active,worker_pid=child.pid)
                else:
                    atom(args.output/'last_worker_exit.json',dict(session_id=active,returncode=code,utc_ns=time.time_ns(),automatic_retry=False))
                    log.close();log=None;child=None
                    status.update(status='WAITING_FOR_NEW_ACTIVATION',session_id=active,last_returncode=code)
            else:
                try:
                    meta=loads(client.get('/gpu-link.json'));sid=meta.get('session_id','')
                    if not re.fullmatch(r'gpu-[a-f0-9]{32}',sid):raise ValueError('invalid session identity')
                    if (ledger/(sid+'.json')).exists():
                        status.update(status='WAITING_FOR_NEW_ACTIVATION',session_id=sid)
                    else:
                        lifetime=remaining_lifetime(loads(client.get('/status')),sid)
                        sid,files=checked_activation(meta,client.get('/gpu-link.zip'),trusted)
                        # Record intent before local copying/starting; any failure is retained,
                        # never silently retried against the same activation.
                        atom(ledger/(sid+'.json'),dict(session_id=sid,utc_ns=time.time_ns(),descriptor=meta))
                        case=args.output/sid;case.mkdir();package=case/'package';package.mkdir()
                        for name,raw in files.items():(package/name).write_bytes(raw)
                        check_package(package)
                        prepared=wsl_prepare(args.distribution,args.wsl_root,sid,files)
                        access=dict(client.access,session_id=sid);atom(case/'access.json',access)
                        command=[sys.executable,'-B',str(package/'gpu_windows_bridge.py'),'--run',
                            '--access',str(case/'access.json'),'--output',str(case/'bridge_results'),
                            '--stop-file',str(case/'stop.flag'),
                            '--distribution',args.distribution,'--wsl-python',args.wsl_python,
                            '--wsl-package',prepared['package'],'--wsl-output',prepared['output'],
                            '--wsl-base-kit',args.wsl_base_kit,'--lifetime-sec',str(lifetime)]
                        if args.prior_results:command+=['--prior-results',str(args.prior_results)]
                        atom(case/'command.json',dict(argv=command,local_configuration_only=True))
                        log=(case/'bridge.log').open('xb');child=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT)
                        active=sid;status.update(status='BOUNDED_WORKER_STARTING',session_id=sid,worker_pid=child.pid)
                except (OSError,ValueError,KeyError,TypeError,RuntimeError,subprocess.SubprocessError,zipfile.BadZipFile) as exc:
                    status.update(status='WAITING_OR_REVIEW_REQUIRED',error=type(exc).__name__+': '+str(exc))
            atom(args.output/'status.json',status)
            # Idle polling does not perform inference, retry a job, or advance physics.
            for _ in range(10):
                if (args.output/'stop.flag').exists():break
                time.sleep(.5)
    finally:
        if child is not None and child.poll() is None:
            # Worker stdin closes with the reviewed bridge; its own finite watchdog
            # remains authoritative. Do not terminate arbitrary WSL/Python processes.
            (args.output/active/'stop.flag').touch()
            try:child.wait(timeout=130.)
            except subprocess.TimeoutExpired:
                child.terminate();child.wait(timeout=15.)
        if log:log.close()
        atom(args.output/'status.json',dict(status='STOPPED',utc_ns=time.time_ns(),pid=os.getpid(),physical_steps=0))
        lock.close()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run',action='store_true');p.add_argument('--access',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);p.add_argument('--prior-results',type=Path)
    p.add_argument('--distribution',default='Ubuntu-20.04')
    p.add_argument('--wsl-python',default='/home/lv/miniconda3/envs/grasp6d118/bin/python')
    p.add_argument('--wsl-base-kit',required=True)
    p.add_argument('--wsl-root',default='/home/lv/simulation_validation_gpu/resident_service')
    args=p.parse_args()
    if not args.run:
        print('PLAN ONLY: fixed Windows discovery, locally pinned adapters, bounded per-activation CUDA.');return 0
    run(args);return 0


if __name__=='__main__':raise SystemExit(main())
