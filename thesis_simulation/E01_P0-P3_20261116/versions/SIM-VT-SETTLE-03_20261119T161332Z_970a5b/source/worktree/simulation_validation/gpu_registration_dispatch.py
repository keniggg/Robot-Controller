"""Wait for the actual CUDA worker within a bounded session, then qualify once.

This host-side process never contacts a network endpoint. It starts only the
fixed kernel-isolated historical-frame client check, never arbitrary commands.
"""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

from .evidence import checked_path, reference, write_new
from .gpu_channel import load_session
from .gpu_wire import atom, loads
from .isolation import WORKSPACE, _storage


def ready(status, session, now_ns=None):
    now_ns=time.monotonic_ns() if now_ns is None else now_ns
    return (status.get('status')=='ready' and status.get('session_id')==session['session_id']
            and status.get('expected_runtime')==session['expected_runtime']
            and 0<=now_ns-status.get('received_monotonic_ns',0)<6_000_000_000)


def registration_window(session_path, session, broker_ready=None, now=None):
    """A resumed task does not inherit or manufacture a prior user pause timer."""
    now=time.time() if now is None else float(now)
    if session.get('pause_request'):
        request=loads(checked_path(session['pause_request']).read_bytes())
        deadline=float(request['deadline_epoch_sec'])
        if not 0<deadline-now<=7200 or request.get('duration_sec')!=7200:
            raise ValueError('unexpired explicit two-hour task deadline required')
        return deadline,dict(pause_request=session['pause_request'])
    expected=Path(session_path).resolve(strict=True).parent/'broker/ready.json'
    if broker_ready is None or Path(broker_ready).resolve(strict=True)!=expected:
        raise ValueError('fresh broker ready record from this session required')
    report=loads(expected.read_bytes())
    started=report['started_utc_ns']/1e9
    lifetime=float(report['lifetime_sec'])
    if (report.get('session_id')!=session['session_id']
            or report.get('role')!='prediction_data_only_not_robot_control'
            or report.get('explicit_pause_request') is not None
            or not 0<lifetime<=1800 or not 0<=now-started<lifetime-90):
        raise ValueError('broker must be current, bound, and have a finite unexpired registration window')
    return started+lifetime,dict(broker_ready=reference(expected))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('operation',choices=('plan','run'),default='plan',nargs='?')
    for key in ('session','source-manifest','sensor','scene-manifest','output'):
        p.add_argument('--'+key,type=Path,required=True)
    p.add_argument('--broker-ready',type=Path,
        help='immutable ready record for a normal <=1800 second session without a user pause timer')
    args=p.parse_args()
    session=load_session(args.session)
    deadline,window=registration_window(args.session,session,args.broker_ready)
    storage,binding=_storage(args.output,'ssd')
    if args.output.resolve()!=args.session.resolve().parent/'registration_dispatch':
        raise ValueError('dispatcher must be bound to this session')
    plan=dict(session_id=session['session_id'],**window,
        source_manifest=reference(args.source_manifest),sensor=reference(args.sensor/'sensor.json'),
        scene_manifest=reference(args.scene_manifest),storage_binding=binding,
        start_inference_only_after_fresh_registration=True,maximum_requests=1,physics_steps=0,
        stop_accepting_at_epoch_sec=deadline-90,original_prediction_timeout_sec=60)
    if args.operation=='plan':print(json.dumps(plan,indent=2));return 0
    args.output.mkdir();write_new(args.output/'plan.json',plan)
    stop=threading.Event();child=None
    def interrupt(*_):
        stop.set()
        if child and child.poll() is None:child.send_signal(signal.SIGINT)
    signal.signal(signal.SIGTERM,interrupt);signal.signal(signal.SIGINT,interrupt)
    atom(args.output/'registration_watch.json',dict(status='WAITING_FOR_ACTUAL_WORKER',
        deadline_utc=datetime.fromtimestamp(deadline,timezone.utc).isoformat(),session_id=session['session_id']))
    status_path=args.session.parent/'broker/worker_status.json'
    last_storage_check=0.;status={};qualifier=None
    try:
        while not stop.is_set() and time.time()<deadline-90:
            if time.monotonic()-last_storage_check>10:
                storage.validate(args.output,expected=binding);last_storage_check=time.monotonic()
            try:status=loads(status_path.read_bytes())
            except FileNotFoundError:status={}
            if ready(status,session):break
            stop.wait(.25)
        else:
            reason='USER_PAUSED' if stop.is_set() else 'REGISTRATION_DEADLINE_ELAPSED'
            write_new(args.output/'results.json',dict(status=reason,inference_attempts=0,physical_steps=0))
            return 0
        atom(args.output/'registration_watch.json',dict(status='QUALIFYING_ONCE',
             worker_id=status['worker_id'],received_monotonic_ns=status['received_monotonic_ns']))
        case=Path(session['experiment_root'])/'historical_roundtrip';case.mkdir()
        command=[sys.executable,'-B','-m','simulation_validation.isolation','run','--output',str(case/'physics'),
            '--source-manifest',str(args.source_manifest),'--cpus','4,5','--timeout-sec','85','--',
            '-m','simulation_validation.gpu_roundtrip_check','--session',str(args.session),
            '--sensor',str(args.sensor),'--scene-manifest',str(args.scene_manifest),'--wait-sec','0']
        write_new(args.output/'command.json',dict(argv=command,trigger='fresh_registered_original_cuda_worker'))
        with (args.output/'qualifier_stdout.log').open('x') as log:
            child=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,cwd=str(WORKSPACE))
            from .gpu_status_input import deliver
            qualify_deadline=min(time.monotonic()+90.,time.monotonic()+max(1.,deadline-time.time()))
            while child.poll() is None:
                deliver(args.session,case/'physics')
                if time.monotonic()>=qualify_deadline:raise TimeoutError('finite qualifier deadline')
                time.sleep(.05)
            code=child.returncode
        result_path=case/'physics/results.json';isolation_path=case/'physics/isolation_result.json'
        qualifier=loads(result_path.read_bytes()) if result_path.is_file() else None
        isolation=loads(isolation_path.read_bytes()) if isolation_path.is_file() else None
        passed=bool(code==0 and qualifier and qualifier.get('status')=='ORIGINAL_CLIENT_REAL_CUDA_ROUNDTRIP_PASSED'
                    and isolation and isolation.get('passed'))
        outcome=dict(status='ROUNDTRIP_PASSED' if passed else 'ROUNDTRIP_NOT_PASSED',
            returncode=code,qualifier=reference(result_path) if result_path.is_file() else None,
            isolation=reference(isolation_path) if isolation_path.is_file() else None,
            physical_steps=0,complete_task_trials=0,automatic_retry=False)
        write_new(args.output/'results.json',outcome)
        atom(args.output/'registration_watch.json',outcome)
        (args.output/'analysis_summary.md').write_text(json.dumps(outcome,indent=2)+'\n\n'
            'One original-client historical RGB-D transport check only. No physical or complete-task success is implied.\n')
        return 0 if passed else 1
    except Exception as exc:
        write_new(args.output/'dispatcher_error.json',dict(error=type(exc).__name__+': '+str(exc)))
        raise
    finally:
        if child and child.poll() is None:
            child.send_signal(signal.SIGINT)
            try:child.wait(timeout=10.)
            except subprocess.TimeoutExpired:child.terminate();child.wait(timeout=10.)


if __name__=='__main__':raise SystemExit(main())
