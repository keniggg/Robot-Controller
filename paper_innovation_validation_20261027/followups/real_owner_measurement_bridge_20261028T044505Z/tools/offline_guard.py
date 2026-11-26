"""Audit all Python file I/O; prohibit external actions and confine writes."""
import os
from pathlib import Path
import stat
import sys
import threading

_ACTIVE=False
_STATE=None


def is_active():return _ACTIVE
def audit_state():return _STATE


def install(output_root,allowed_child_scripts=()):
    global _ACTIVE,_STATE
    if _ACTIVE:raise RuntimeError('one immutable guard per process')
    root=Path(output_root).resolve()
    allowed={str(Path(p).resolve()) for p in allowed_child_scripts}
    state=dict(write_root=str(root),reads={},writes={},mutations={},blocked=[],allowed_children=[],
        external_access_allowed=False,all_new_persistent_writes_restricted=True)
    lock=threading.RLock()
    forbidden=('rospy','roslaunch','rosgraph','tf2_ros','pyrealsense2','torch','tensorflow','onnxruntime')
    def resolved(value,dir_fd=None,follow_final=True):
        if isinstance(value,int):
            try:return os.readlink('/proc/self/fd/'+str(value))
            except OSError:return 'fd:'+str(value)
        p=Path(os.fsdecode(value))
        if not p.is_absolute() and isinstance(dir_fd,int) and dir_fd>=0:
            p=Path(os.readlink('/proc/self/fd/'+str(dir_fd)))/p
        p=p.absolute()
        return str(p.resolve() if follow_final else p.parent.resolve()/p.name)
    def count(kind,path):
        with lock:state[kind][path]=state[kind].get(path,0)+1
    def block(reason):
        with lock:state['blocked'].append(reason)
        raise PermissionError('offline guard refused: '+reason)
    def check_write(value,dir_fd=None,follow_final=True):
        path=resolved(value,dir_fd,follow_final)
        if path=='/dev/null':return path  # No persistent file creation; explicit stdio sink.
        if path.startswith('pipe:['):return path  # Only already-open IPC pipe FDs; approved writer child uses pipes, no persistent path.
        try:Path(path).relative_to(root)
        except ValueError:block('write_outside_worker_root:'+path)
        return path
    def audit(event,args):
        if event=='import' and any(args[0]==n or args[0].startswith(n+'.') for n in forbidden):
            block('forbidden_import:'+args[0])
        if event in ('socket.__new__','socket.connect','socket.bind','os.system','os.exec','os.posix_spawn','pty.spawn'):
            block(event)
        if event=='subprocess.Popen':
            argv=list(args[1]);cwd=Path(args[2] or os.getcwd()).resolve()
            try:
                if str(args[0])==sys.executable and argv[:3]==[sys.executable,'-I','-B'] and len(argv) in (10,12):
                    valid=(str(Path(argv[3]).resolve()) in allowed and Path(argv[3]).name=='writer_process.py' and argv[4]=='--output'
                           and argv[6]=='--max-event' and argv[8]=='--origin' and argv[9]=='synthetic_fixture'
                           and (len(argv)==10 or argv[10]=='--synthetic-fault'))
                    check_write(argv[5])
                else:
                    split=argv.index('--');tail=argv[split+1:]
                    valid=(str(args[0])=='/usr/bin/strace' and tail[:3]==[sys.executable,'-I','-B'] and len(tail)==8
                        and str(Path(tail[3]).resolve()) in allowed and tail[4]=='--test' and tail[6]=='--output')
                    check_write(tail[7])
                cwd.relative_to(root)
            except (ValueError,IndexError,TypeError):valid=False
            if not valid:block('subprocess.Popen:'+repr(argv))
            with lock:state['allowed_children'].append(dict(argv=argv,cwd=str(cwd)))
        elif event=='open':
            value,mode,flags=args
            writing=(isinstance(mode,str) and any(c in mode for c in 'wax+')) or bool(flags & (os.O_WRONLY|os.O_RDWR|os.O_CREAT|os.O_TRUNC|os.O_APPEND))
            if writing:count('writes',check_write(value))
            else:count('reads',resolved(value))
        elif event=='os.mkdir':count('mutations',check_write(args[0],args[2] if len(args)>2 else None))
        elif event in ('os.remove','os.rmdir'):
            count('mutations',check_write(args[0],args[1] if len(args)>1 else None,False))
        elif event in ('os.rename','os.link'):
            count('mutations',check_write(args[0],args[2] if len(args)>2 else None,False))
            count('mutations',check_write(args[1],args[3] if len(args)>3 else None,False))
        elif event=='os.symlink':count('mutations',check_write(args[1],args[2] if len(args)>2 else None,False))
        elif event in ('os.chmod','os.utime','os.truncate'):
            count('mutations',check_write(args[0],args[2] if len(args)>2 and isinstance(args[2],int) else None))
    sys.dont_write_bytecode=True
    sys.addaudithook(audit)
    _ACTIVE=True;_STATE=state
    return state['blocked']
