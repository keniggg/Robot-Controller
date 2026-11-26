"""Bounded display session: isolated physics, separate GET-only display relay."""
import argparse
import concurrent.futures
import json
import os
import signal
from pathlib import Path
import subprocess
import sys
import time

from .evidence import reference,write_new
from .isolation import _storage,run_isolated,WORKSPACE


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation',choices=('plan','run'),nargs='?',default='plan')
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--source-manifest',type=Path,required=True)
    parser.add_argument('--listen',required=True)
    parser.add_argument('--port',type=int,default=8766)
    parser.add_argument('--cycles',type=int,default=200)
    parser.add_argument('--until-stopped',action='store_true',
        help='Keep isolated display physics running until the operator stops this session')
    args=parser.parse_args()
    storage,binding=_storage(args.output,'ssd')
    if not 1<=args.cycles<=200:raise ValueError('bounded cycle count required')
    plan=dict(output=str(args.output),source_manifest=reference(args.source_manifest),
        listen=args.listen,port=args.port,cycles=args.cycles,storage_binding=binding,
        hardware_access=False,physics_network=False,display_get_only=True,
        production_configuration_changes=False)
    plan.update(until_stopped=args.until_stopped,
        lifetime='until_operator_stop' if args.until_stopped else 'bounded_cycles',
        producer_progress_watchdog_sec=30. if args.until_stopped else None)
    if args.operation=='plan':print(json.dumps(plan,indent=2));return 0
    args.output.mkdir();write_new(args.output/'session_plan.json',plan)
    (args.output/'relay').mkdir();(args.output/'relay/empty').mkdir()
    capture=args.output/'physics'
    stopping=False
    def stop_signal(signum,frame):
        nonlocal stopping
        stopping=True
    signal.signal(signal.SIGTERM,stop_signal);signal.signal(signal.SIGINT,stop_signal)
    def request_stop(reason):
        marker=capture/'display_stop.json'
        if capture.is_dir() and not marker.exists():
            write_new(marker,dict(reason=reason,requested_ns=time.time_ns(),
                scope='this isolated display producer only',hardware_access=False))
    executor=concurrent.futures.ThreadPoolExecutor(max_workers=1)
    producer=['-m','simulation_validation.visual_capture','--case','0','--pace']
    producer+=['--until-stopped'] if args.until_stopped else ['--cycles',str(args.cycles)]
    future=executor.submit(run_isolated,capture,args.source_manifest,
        producer,cpus=[4],timeout_sec=30. if args.until_stopped else 1500,
        display_until_stopped=args.until_stopped)
    process=None
    try:
        deadline=time.monotonic()+90.
        while not (capture/'scene/frames.json').is_file():
            if stopping:
                request_stop('operator_stop');return 0
            if future.done():raise RuntimeError('physics process ended before display was prepared: '+str(future.result()))
            if time.monotonic()>deadline:raise RuntimeError('first display state timed out')
            time.sleep(.25)
        # Publication of frames precedes final manifest by a few instructions.
        while 'frames.json' not in json.loads((capture/'scene/manifest.json').read_text())['files']:
            if time.monotonic()>deadline:raise RuntimeError('scene manifest finalization timed out')
            time.sleep(.05)
        url='http://%s:%d'%(args.listen,args.port)
        package_command=[sys.executable,'-B','-m','simulation_validation.visual_package',
            '--capture',str(capture),'--output',str(args.output/'package'),'--source',url]
        with (args.output/'package.log').open('w') as log:
            subprocess.run(package_command,cwd=str(WORKSPACE),stdout=log,stderr=subprocess.STDOUT,check=True)
        relay_dir=args.output/'relay'
        relay_command=['/usr/bin/bwrap','--die-with-parent','--new-session','--unshare-user',
            '--unshare-pid','--unshare-ipc','--unshare-uts','--cap-drop','ALL',
            '--ro-bind','/','/','--dev','/dev','--proc','/proc','--tmpfs','/tmp','--tmpfs','/var/tmp',
            '--ro-bind',str(relay_dir/'empty'),'/sys','--ro-bind',str(relay_dir/'empty'),'/run',
            '--bind',str(relay_dir),str(relay_dir),'--chdir',str(WORKSPACE),
            '/usr/bin/python3','-B','-s','-m','simulation_validation.display_relay',
            '--listen',args.listen,'--port',str(args.port),
            '--bundle',str(args.output/'package/viewer.zip'),'--state',str(capture/'latest.json'),
            '--manifest',str(capture/'scene/manifest.json'),'--ready',str(relay_dir/'ready.json')]
        write_new(relay_dir/'command.json',dict(argv=relay_command,shared_network_for_inbound_only=True,
            outbound_connect_denied_in_relay=True,private_devices=True,production_read_only=True))
        with (relay_dir/'stdout.log').open('w') as log:
            process=subprocess.Popen(relay_command,stdout=log,stderr=subprocess.STDOUT,
                env=dict(PATH='/usr/bin:/bin',LANG='C.UTF-8',PYTHONPATH=str(WORKSPACE),PYTHONNOUSERSITE='1'))
            deadline=time.monotonic()+10.
            while not (relay_dir/'ready.json').is_file():
                if process.poll() is not None:raise RuntimeError('display relay failed; inspect relay/stdout.log')
                if time.monotonic()>deadline:raise RuntimeError('display relay readiness timed out')
                time.sleep(.1)
            write_new(args.output/'ready.json',dict(url=url,download=url+'/viewer.zip',
                manifest=reference(capture/'scene/manifest.json'),bundle=reference(args.output/'package/viewer.zip'),
                run_id=json.loads((capture/'scene/manifest.json').read_text())['run_id'],
                windows_rendering_tested=False,hardware_access=False,
                lifetime=plan['lifetime'],producer_progress_watchdog_sec=plan['producer_progress_watchdog_sec']))
            print('WINDOWS_VIEWER_READY '+url+'/viewer.zip',flush=True)
            while not future.done():
                if stopping:request_stop('operator_stop')
                if process.poll() is not None:
                    request_stop('display_relay_exited');raise RuntimeError('display relay exited')
                time.sleep(.2)
            result=future.result()
            write_new(args.output/'physics_completion.json',result)
            if not result['passed']:raise RuntimeError('isolated display physics failed; inspect physics_completion.json')
            while not stopping and process.poll() is None:time.sleep(.25)
    finally:
        if process is not None and process.poll() is None:
            process.terminate()
            try:process.wait(timeout=5.)
            except subprocess.TimeoutExpired:process.kill();process.wait()
        if not future.done():
            deadline=time.monotonic()+35.
            while not future.done() and time.monotonic()<deadline:
                request_stop('operator_stop' if stopping else 'session_cleanup');time.sleep(.2)
        executor.shutdown(wait=True)
        if future.done() and not future.exception() and not (args.output/'physics_completion.json').exists():
            write_new(args.output/'physics_completion.json',future.result())
        storage.validate(args.output,expected=binding)


if __name__=='__main__':main()
