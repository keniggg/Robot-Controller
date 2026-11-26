"""Private kernel namespace with no serial/video devices, no ROS transport, no plugins."""
import hashlib,json,os,subprocess,sys,tempfile
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"controller_integration"))
from frozen import HERE,PREP,verify_prep,digest
lock=HERE.parent/'SIM-VT-ROBUST-03A_20261123T061459Z_9b7d04/restore_design/locked_inputs.json'
def main():
    out=Path(tempfile.mkdtemp(prefix='start_',dir=HERE/'admission')); empty=out/'empty';empty.mkdir()
    runtime=Path(json.loads(lock.read_bytes())['inputs']['runtime___init__.py']['path']).parent
    env=dict(PATH='/usr/bin:/bin',LANG='C.UTF-8',LC_ALL='C.UTF-8',MUJOCO_GL='disable',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',INTEGRATED_SANDBOX='1',INTEGRATED_HOST_NET_NS=os.readlink('/proc/self/ns/net'),SIMULATION_VALIDATION_OUTPUT=str(out))
    env.update({'HOST_NS_'+n:os.readlink('/proc/self/ns/'+n) for n in ('net','pid','mnt')})
    script=HERE/'admission/local_start.py'
    cmd=['/usr/bin/bwrap','--die-with-parent','--new-session','--unshare-all','--cap-drop','ALL','--ro-bind','/','/','--ro-bind',str(HERE.parent),str(HERE.parent),'--dev','/dev','--proc','/proc','--tmpfs','/tmp','--tmpfs','/var/tmp','--ro-bind',str(empty),'/sys','--ro-bind',str(empty),'/run','--ro-bind',str(empty),str(runtime/'plugin'),'--bind',str(out),str(out),'--chdir',str(out),'/usr/bin/python3','-I','-B','-S',str(script)]
    verify_prep('source/private_probe.py','source/launch_private_probe.py')
    (out/'launch.json').write_text(json.dumps(dict(argv=cmd,env=env,study_source_sha256={p.relative_to(HERE).as_posix():digest(p) for d in ['controller_integration','measurement','admission'] for p in (HERE/d).glob('*.py')}),indent=2))
    with (out/'child.log').open('xb') as f:
        p=subprocess.run(cmd,env=env,close_fds=True,stdin=subprocess.DEVNULL,stdout=f,stderr=subprocess.STDOUT,timeout=90)
    (out/'exit.json').write_text(json.dumps(dict(returncode=p.returncode)))
    print(out,p.returncode);return p.returncode
if __name__=='__main__':sys.exit(main())
