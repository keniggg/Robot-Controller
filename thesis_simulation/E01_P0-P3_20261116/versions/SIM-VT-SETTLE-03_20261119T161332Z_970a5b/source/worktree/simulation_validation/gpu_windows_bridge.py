"""Separate reviewed Windows sidecar: authenticated data relay, never viewer/control."""
import argparse
import base64
import http.client
import os
from pathlib import Path
import queue
import ssl
import subprocess
import sys
import threading
import time
from urllib.parse import urlparse

try:
    from .gpu_wire import MAX_BYTES, atom, dumps, loads, sha, validate_job
    from .gpu_wsl_worker import check_package
except ImportError:
    from gpu_wire import MAX_BYTES, atom, dumps, loads, sha, validate_job
    from gpu_wsl_worker import check_package

EVIDENCE_NAMES = {'operator':'results/cuda_operator_probe.json','results':'results/results.json',
    'execution':'results/execution.json','response':'results/response.json',
    'report':'GPU_CHECK_REPORT.md','build':'build_provenance.log'}


class PinnedClient:
    def __init__(self, access):
        self.access=access;self.endpoint=urlparse(access['url']);self.worker_id=None
        if self.endpoint.scheme!='https' or self.endpoint.hostname!='192.168.26.129' or self.endpoint.port!=8769:
            raise ValueError('dedicated simulation TLS endpoint only')
        self.context=ssl.create_default_context(cadata=access['certificate_pem'])
        self.context.minimum_version=ssl.TLSVersion.TLSv1_2

    def request(self, route, value=None):
        if route not in ('/next','/register','/result','/evidence','/status'):
            raise ValueError('no command/control or production routes')
        conn=http.client.HTTPSConnection(self.endpoint.hostname,self.endpoint.port,context=self.context,timeout=5.)
        try:
            conn.connect()
            if sha(conn.sock.getpeercert(binary_form=True))!=self.access['certificate_sha256']:
                raise ssl.SSLError('pinned certificate differs')
            headers={'Authorization':'Bearer '+self.access['bearer_token'],'Content-Type':'application/json'}
            if self.worker_id:headers['X-Worker-Id']=self.worker_id
            body=None if value is None else dumps(value)
            conn.request('GET' if value is None else 'POST',route,body=body,headers=headers)
            response=conn.getresponse();raw=response.read(MAX_BYTES+1)
            if response.status!=200:raise RuntimeError('GPU relay HTTP %s: %s'%(response.status,raw[:500]))
            return loads(raw)
        finally:conn.close()


class Worker:
    def __init__(self, command, log, env):
        self.proc=subprocess.Popen(command,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=log,env=env)
        self.responses=queue.Queue(maxsize=2)
        def reader():
            try:
                while True:
                    raw=self.proc.stdout.readline(MAX_BYTES+1)
                    if not raw:raise EOFError('WSL CUDA worker exited')
                    if len(raw)>MAX_BYTES or not raw.endswith(b'\n'):raise ValueError('bounded WSL frame required')
                    self.responses.put(loads(raw),timeout=5.)
            except BaseException as exc:
                self.responses.put(exc)
        threading.Thread(target=reader,daemon=True).start()

    def receive(self, timeout):
        value=self.responses.get(timeout=timeout)
        if isinstance(value,BaseException):raise value
        return value

    def send(self, value):
        self.proc.stdin.write(dumps(value)+b'\n');self.proc.stdin.flush()

    def close(self):
        if self.proc.poll() is None:
            try:self.send({'kind':'stop'});self.proc.stdin.close();self.proc.wait(timeout=10.)
            except (OSError,subprocess.TimeoutExpired):self.proc.terminate();self.proc.wait(timeout=10.)


def run(args):
    if os.name!='nt':raise RuntimeError('Windows host sidecar required; not the VMware physics process')
    root=Path(__file__).resolve().parent;package=check_package(root)
    session=loads((root/'session_public.json').read_bytes())
    if session['session_id']!=package['session_id']:raise ValueError('package session mismatch')
    access=loads(args.access.read_bytes());client=PinnedClient(access)
    if access['session_id']!=session['session_id']:raise ValueError('access session mismatch')
    args.output.mkdir(parents=False,exist_ok=False)
    worker=None;began=time.monotonic();count=0;failure=None
    command=['wsl.exe','--distribution',args.distribution,'--exec',args.wsl_python,'-B','-s',
        args.wsl_package+'/gpu_wsl_worker.py','--run','--base-kit',args.wsl_base_kit,
        '--session',args.wsl_package+'/session_public.json','--output',args.wsl_output,
        '--lifetime-sec',str(args.lifetime_sec)]
    atom(args.output/'command.json',dict(argv=command,locally_configured=True,remote_commands_allowed=False))
    env=dict(os.environ,PYTHONUNBUFFERED='1',PYTHONDONTWRITEBYTECODE='1',OMP_NUM_THREADS='2',
             MKL_NUM_THREADS='2',OPENBLAS_NUM_THREADS='1')
    for key in list(env):
        if key.startswith('ROS_') or key in ('PYTHONPATH','PYTHONHOME'):env.pop(key,None)
    try:
        with (args.output/'wsl_stderr.log').open('xb') as log:
            worker=Worker(command,log,env)
            ready=worker.receive(180.)
            if ready.get('kind')!='ready':raise ValueError('actual CUDA worker startup report required')
            atom(args.output/'worker_startup.json',ready['report'])
            result=client.request('/register',ready['report']);client.worker_id=result['worker_id']
            atom(args.output/'registration.json',result)
            if args.prior_results:
                for key,name in EVIDENCE_NAMES.items():
                    path=args.prior_results/name
                    if not path.is_file():continue
                    raw=path.read_bytes()
                    client.request('/evidence',dict(key=key,sha256=sha(raw),data_b64=base64.b64encode(raw).decode()))
            deadline=began+args.lifetime_sec
            while (time.monotonic()<deadline and count<session['max_predictions']
                    and not (args.stop_file and args.stop_file.exists())):
                if worker.proc.poll() is not None:raise RuntimeError('WSL worker stopped')
                polled=time.monotonic();value=client.request('/next')
                atom(args.output/'status.json',dict(status='WAITING_FOR_RGBD' if value is None else 'PREDICTING',
                     session_id=session['session_id'],worker_id=client.worker_id,utc_ns=time.time_ns(),inferences=count,
                     note='GPU link polling is not MuJoCo progression'))
                if value is None:time.sleep(.2);continue
                if value.get('limit_reached'):break
                validate_job(value['job'],session)
                remaining=value['remaining_sec']-(time.monotonic()-polled)
                if remaining<=0:raise TimeoutError('job deadline elapsed in transfer')
                worker.send(dict(job=value['job'],remaining_sec=remaining))
                response=worker.receive(min(remaining+2.,deadline-time.monotonic()))
                if response.get('kind')!='result':raise ValueError('prediction result expected')
                count+=1
                atom(args.output/('reply_%03d.json'%count),response)
                accepted=client.request('/result',response['reply'])
                atom(args.output/('receipt_%03d.json'%count),accepted)
                if response['reply'].get('error') or not accepted.get('accepted'):
                    raise RuntimeError('prediction failed or exceeded original request deadline; no retry')
    except BaseException as exc:
        failure=type(exc).__name__+': '+str(exc)
        raise
    finally:
        if worker:worker.close()
        atom(args.output/'results.json',dict(inference_calls=count,wall_sec=time.monotonic()-began,
             failure=failure,physical_steps=0,complete_task_trials=0,viewer_unchanged=True))
        atom(args.output/'status.json',dict(status='STOPPED',error=failure,utc_ns=time.time_ns()))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run',action='store_true');p.add_argument('--access',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);p.add_argument('--prior-results',type=Path)
    p.add_argument('--stop-file',type=Path,help='local graceful stop only; never an HTTP control')
    p.add_argument('--distribution',default='Ubuntu-20.04')
    p.add_argument('--wsl-python',default='/home/lv/miniconda3/envs/grasp6d118/bin/python')
    for name in ('wsl-package','wsl-base-kit','wsl-output'):p.add_argument('--'+name,required=True)
    p.add_argument('--lifetime-sec',type=float,default=1800.)
    args=p.parse_args()
    if not 0<args.lifetime_sec<=1800:raise ValueError('bounded bridge lifetime required')
    if not args.run:
        print('PLAN ONLY: independent Windows data bridge to offline WSL CUDA; original viewer unchanged.');return 0
    run(args);return 0


if __name__=='__main__':raise SystemExit(main())
