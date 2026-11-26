"""Fixed local start/status/stop entry for bounded simulation CUDA activations.

The stable TLS identity belongs to this service, not a physics run. Each reviewed
start creates a new data session and immutable evidence. No HTTP control API,
automatic activation, production endpoint, Windows command, or hardware access.
"""
import argparse
from datetime import datetime,timezone
import fcntl
import hashlib
import json
import os
from pathlib import Path
import secrets
import ssl
import subprocess
import sys
import time
import uuid

from .evidence import reference,write_new
from .gpu_link_bundle import build
from .gpu_probe_delivery import load_access
from .gpu_wire import atom,loads
from .isolation import WORKSPACE,_storage

ROOT=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_cuda_service')
BROKER='simulation-cuda-data-v1.service'
DISPATCH='simulation-cuda-qualifier-v1.service'


def unit_info(unit):
    r=subprocess.run(['systemctl','--user','show',unit,'-p','ActiveState','-p','MainPID','-p','ExecStart'],
        capture_output=True,text=True,timeout=5)
    return dict(line.split('=',1) for line in r.stdout.splitlines() if '=' in line)


def stop_owned(unit, session):
    info=unit_info(unit)
    if info.get('ActiveState') not in ('active','activating','deactivating'):return
    module='simulation_validation.gpu_broker' if unit==BROKER else 'simulation_validation.gpu_registration_dispatch'
    if module not in info.get('ExecStart','') or str(session) not in info.get('ExecStart',''):
        raise RuntimeError('refusing to stop a process without matching simulation ownership')
    subprocess.run(['systemctl','--user','stop',unit],check=True,timeout=20)


def worker_is_fresh(broker, worker, activation, now_ns=None):
    """A last ready file cannot keep a stopped service logically online."""
    now_ns=time.monotonic_ns() if now_ns is None else now_ns
    received=worker.get('received_monotonic_ns')
    return bool(broker.get('ActiveState')=='active' and broker.get('MainPID') not in (None,'0')
        and activation and worker.get('session_id')==activation.get('session_id')
        and worker.get('status')=='ready' and type(received) is int
        and 0<=now_ns-received<6_000_000_000)


def status():
    current=loads((ROOT/'current.json').read_bytes()) if (ROOT/'current.json').is_file() else None
    result=dict(kind='fixed_simulation_cuda_service',url='https://192.168.26.129:8769',
        broker=unit_info(BROKER),activation=current,hardware_connected=False,windows_codex_ui_observable=False)
    if current:
        path=Path(current['session']).parent/'broker/worker_status.json'
        if path.is_file():
            worker=loads(path.read_bytes());age=(time.monotonic_ns()-worker.get('received_monotonic_ns',0))/1e9
            result['worker']={k:v for k,v in worker.items() if k not in ('health_b64',)}
            result['worker_fresh']=worker_is_fresh(result['broker'],worker,current)
            result['worker_age_sec']=age
    return result


def initialize():
    if not ROOT.exists():
        storage,binding=_storage(ROOT,'ssd');ROOT.mkdir(mode=0o700)
        write_new(ROOT/'storage_binding.json',binding)
    storage,binding=_storage(ROOT/('unused-'+uuid.uuid4().hex),'ssd')
    storage.validate(ROOT,expected=loads((ROOT/'storage_binding.json').read_bytes()))
    access_dir=ROOT/'access';access=access_dir/'access.json'
    if not access.exists():
        access_dir.mkdir(mode=0o700)
        key=access_dir/'private-key.pem';cert=access_dir/'certificate.pem'
        old_mask=os.umask(0o077)
        try:
            subprocess.run(['openssl','req','-x509','-newkey','rsa:2048','-sha256','-nodes',
                '-days','365','-keyout',str(key),'-out',str(cert),'-subj','/CN=192.168.26.129',
                '-addext','subjectAltName=IP:192.168.26.129'],check=True,capture_output=True,timeout=15)
            write_new(access,dict(schema=1,allowed_peer='192.168.26.1',bearer_token=secrets.token_hex(32),
                certificate_sha256=hashlib.sha256(ssl.PEM_cert_to_DER_cert(cert.read_text())).hexdigest()))
        finally:os.umask(old_mask)
    load_access(access)
    return storage,binding,access


def launch(unit, command, runtime):
    args=['systemd-run','--user','--collect','--unit',unit,'--property=WorkingDirectory='+str(WORKSPACE),
        '--property=RuntimeMaxSec='+str(runtime),'--property=TimeoutStopSec=15','--property=KillSignal=SIGINT',*command]
    r=subprocess.run(args,capture_output=True,text=True,timeout=15)
    if r.returncode:raise RuntimeError('simulation service launch failed: '+r.stderr)
    return dict(argv=args,stdout=r.stdout,stderr=r.stderr,returncode=r.returncode)


def start(args):
    storage,binding,access=initialize()
    with (ROOT/'activation.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        if unit_info(BROKER).get('ActiveState') in ('active','activating','deactivating'):
            raise RuntimeError('CUDA activation already running; reuse it or explicitly stop it first')
        output=args.output.resolve()
        _storage(output,'ssd');output.mkdir();(output/'experiments').mkdir()
        write_new(output/'scope.json',dict(schema=1,session_id='gpu-'+uuid.uuid4().hex,
            purpose='operator-started finite activation behind a fixed service identity',
            storage_binding=binding,max_bridge_lifetime_sec=args.lifetime_sec,max_bridge_predictions=32,
            fixed_service_root=str(ROOT),automatic_activation=False,production_endpoints_contacted=False))
        descriptor=build(output,args.source_manifest,args.base_kit)
        session=output/'session.json'
        command=[sys.executable,'-B','-m','simulation_validation.gpu_broker','run',
            '--session',str(session),'--access',str(access),'--bundle',str(output/'bundle'),
            '--output',str(output/'broker'),'--lifetime-sec',str(args.lifetime_sec)]
        receipt=dict(schema=1,started_utc=datetime.now(timezone.utc).isoformat(),session=str(session),
            session_id=descriptor['session_id'],source_manifest=reference(args.source_manifest),
            broker_unit=BROKER,qualifier_unit=DISPATCH,bundle=descriptor,
            max_predictions=32,lifetime_sec=args.lifetime_sec,automatic_retry=False,
            fixed_certificate_sha256=load_access(access)[0]['certificate_sha256'])
        receipt['broker_start']=launch(BROKER,command,args.lifetime_sec+30)
        atom(ROOT/'current.json',receipt)
        try:
            until=time.monotonic()+15
            while not (output/'broker/ready.json').is_file():
                if time.monotonic()>until:raise TimeoutError('broker readiness failed; inspect its real logs')
                time.sleep(.1)
            ready=loads((output/'broker/ready.json').read_bytes())
            receipt['service_deadline_epoch_sec']=ready['started_utc_ns']/1e9+ready['lifetime_sec']
            if args.sensor and args.scene_manifest:
                dispatch=[sys.executable,'-B','-m','simulation_validation.gpu_registration_dispatch','run',
                    '--session',str(session),'--source-manifest',str(args.source_manifest),
                    '--sensor',str(args.sensor),'--scene-manifest',str(args.scene_manifest),
                    '--output',str(output/'registration_dispatch'),'--broker-ready',str(output/'broker/ready.json')]
                receipt['qualifier_start']=launch(DISPATCH,dispatch,args.lifetime_sec+20)
            write_new(output/'startup_receipt.json',receipt);atom(ROOT/'current.json',receipt)
            storage.validate(output,expected=binding)
            return dict(session_id=receipt['session_id'],session=str(session),
                service_url='https://192.168.26.129:8769',deadline_epoch_sec=receipt['service_deadline_epoch_sec'],
                status='WAITING_FOR_ACTUAL_WORKER',fixed_credentials=True,auto_restart=False)
        except BaseException:
            stop_owned(DISPATCH,session);stop_owned(BROKER,session)
            raise


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('operation',choices=('plan','start','status','stop'),nargs='?',default='plan')
    for name in ('output','source-manifest','base-kit','sensor','scene-manifest'):
        p.add_argument('--'+name,type=Path)
    p.add_argument('--lifetime-sec',type=float,default=1800.)
    a=p.parse_args()
    if a.operation=='status':result=status()
    elif a.operation=='stop':
        current=loads((ROOT/'current.json').read_bytes());session=Path(current['session'])
        stop_owned(DISPATCH,session);stop_owned(BROKER,session);result=status()
    else:
        if not 300<a.lifetime_sec<=1800 or not all((a.output,a.source_manifest,a.base_kit)):
            p.error('new output, frozen sources, accepted kit and finite 300..1800s activation required')
        if bool(a.sensor)!=bool(a.scene_manifest):p.error('qualification sensor and scene are a pair')
        result=(dict(operation='plan',fixed_service_root=str(ROOT),hardware_connected=False,
            output=str(a.output),lifetime_sec=a.lifetime_sec,maximum_predictions=32)
            if a.operation=='plan' else start(a))
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
