"""Own only the read-only display relay. It does not start experiments."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time

from .evidence import write_new
from .isolation import _storage,WORKSPACE
from .publication import confined


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation',choices=('plan','run'),nargs='?',default='plan')
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--publication-root',type=Path,required=True)
    parser.add_argument('--publication-pointer',type=Path,required=True)
    parser.add_argument('--listen',default='192.168.26.129')
    parser.add_argument('--port',type=int,default=8766)
    parser.add_argument('--viewer-upgrade-manifest',type=Path)
    args=parser.parse_args();storage,binding=_storage(args.output,'ssd')
    root=args.publication_root.resolve(strict=True);confined(args.publication_pointer,root)
    storage.validate(root,expected=binding)
    if args.viewer_upgrade_manifest:
        from .viewer_upgrade import load_upgrade
        load_upgrade(args.viewer_upgrade_manifest,root)
    plan=dict(schema=1,listen=args.listen,port=args.port,publication_root=str(root),
        pointer=str(args.publication_pointer),storage_binding=binding,hardware_access=False,
        automatic_experiments=False,outbound_connect_allowed=False,
        viewer_upgrade_manifest=str(args.viewer_upgrade_manifest) if args.viewer_upgrade_manifest else None)
    if args.operation=='plan':print(json.dumps(plan,indent=2));return 0
    args.output.mkdir();(args.output/'empty').mkdir();write_new(args.output/'plan.json',plan)
    command=['/usr/bin/bwrap','--die-with-parent','--new-session','--unshare-user','--unshare-pid',
        '--unshare-ipc','--unshare-uts','--cap-drop','ALL','--ro-bind','/','/','--dev','/dev',
        '--proc','/proc','--tmpfs','/tmp','--tmpfs','/var/tmp','--ro-bind',str(args.output/'empty'),'/sys',
        '--ro-bind',str(args.output/'empty'),'/run','--bind',str(args.output),str(args.output),
        '--chdir',str(WORKSPACE),'/usr/bin/python3','-B','-s','-m','simulation_validation.display_relay',
        '--listen',args.listen,'--port',str(args.port),'--publication-root',str(root),
        '--publication-pointer',str(args.publication_pointer),'--ready',str(args.output/'ready.json')]
    if args.viewer_upgrade_manifest:command+=['--viewer-upgrade-manifest',str(args.viewer_upgrade_manifest)]
    write_new(args.output/'command.json',dict(argv=command,private_devices=True,production_read_only=True,
        outbound_denied_in_relay=True,automatic_experiments=False))
    stopping=False
    def stop_handler(signum,frame):
        nonlocal stopping
        stopping=True
    signal.signal(signal.SIGTERM,stop_handler);signal.signal(signal.SIGINT,stop_handler)
    with (args.output/'stdout.log').open('w') as log:
        child=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,
            env=dict(PATH='/usr/bin:/bin',LANG='C.UTF-8',PYTHONPATH=str(WORKSPACE),PYTHONNOUSERSITE='1'))
        try:
            while child.poll() is None and not stopping:
                storage.validate(args.output,expected=binding);time.sleep(.5)
            if child.poll() not in (None,0):raise RuntimeError('display relay failed; inspect stdout.log')
        finally:
            if child.poll() is None:
                child.terminate()
                try:child.wait(timeout=5.)
                except subprocess.TimeoutExpired:child.kill();child.wait()
    write_new(args.output/'stopped.json',dict(operator_stopped=stopping,hardware_access=False))


if __name__=='__main__':main()
