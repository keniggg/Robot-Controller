"""Single-launch parent monitor. Model time and host deadlines are separate clocks."""
import argparse
import json
import os
from pathlib import Path
import select
import signal
import socket
import struct
import subprocess
import sys
import time
from authorization.ticket import Blocked, require, sha, canonical
from crash_protection.ledger import put

ROOT=Path(__file__).resolve().parents[1]
POLICY=ROOT/'source_inputs/parent_watchdog_policy.json'
POLICY_HASH='024dc12b6c2b546a6348b127c772286c3696969031865616fccd66cb3a807b99'
_CHILD_CHANNEL=None

def verify_parent_process():
    global _CHILD_CHANNEL
    require(_CHILD_CHANNEL is None, 'MONITOR_ALREADY_BOUND')
    fd=int(os.environ.pop('ROBUST06G_WATCH_FD'))
    channel=socket.socket(fileno=fd)
    pid,uid,_=struct.unpack('3i',channel.getsockopt(socket.SOL_SOCKET,socket.SO_PEERCRED,12))
    require(pid>1 and pid==os.getppid() and uid==os.getuid(),'MONITOR_PEER')
    proc=Path('/proc')/str(pid)
    args=(proc/'cmdline').read_bytes().split(b'\0')
    require(args[1:4]==[b'-B',b'-m',b'one_shot_executor.parent_watch'] and
            (proc/'exe').resolve()==Path(sys.executable).resolve() and
            (proc/'cwd').resolve()==ROOT, 'MONITOR_EXECUTABLE')
    require(channel.recv(64)==b'ARM_ONCE' and pid==os.getppid(), 'MONITOR_HANDSHAKE')
    _CHILD_CHANNEL=channel

def notify_ready():
    require(_CHILD_CHANNEL is not None,'NO_MONITOR')
    _CHILD_CHANNEL.sendall(b'PRE_LOCKED')

def bounded(fd,deadline):
    while True:
        remain=(deadline-time.monotonic_ns())*1e-9
        if remain<=0:raise TimeoutError('PRE_LOCK_DEADLINE')
        if select.select([fd],[],[],remain)[0]:
            data=fd.recv(64)
            require(time.monotonic_ns()<=deadline, 'PRE_LOCK_DEADLINE')
            require(data==b'PRE_LOCKED', 'CHILD_EXIT_OR_WRONG_MARKER')
            return

def watch_child(argv, folder, limits, trial_id, mode):
    """The physical entry below supplies the fixed worker only. Tests supply a software process."""
    parent,child=socket.socketpair(socket.AF_UNIX,socket.SOCK_SEQPACKET)
    env={k:os.environ[k] for k in ('PATH','LANG','LC_ALL') if k in os.environ}
    env.update(ROBUST06G_WATCH_FD=str(child.fileno()),PYTHONDONTWRITEBYTECODE='1')
    proc=None
    rec=dict(mode=mode,trial_id=trial_id,launches=0,automatic_retry=False,
             monitor_pid=os.getpid(),monotonic_start_ns=time.monotonic_ns())
    try:
        with (folder/'watch_stdout.log').open('xb') as out,(folder/'watch_stderr.log').open('xb') as err:
            proc=subprocess.Popen(argv,cwd=ROOT,env=env,stdin=subprocess.DEVNULL,stdout=out,stderr=err,
                                  pass_fds=(child.fileno(),),close_fds=True,start_new_session=True)
            child.close()
            rec.update(launches=1,worker_pid=proc.pid)
            parent.sendall(b'ARM_ONCE')
            bounded(parent, rec['monotonic_start_ns']+limits['startup_ns'])
            rec['monotonic_ready_ns']=time.monotonic_ns()
            deadline=rec['monotonic_ready_ns']+limits['response_ns']
            rc=proc.wait(timeout=max(0.,(deadline-time.monotonic_ns())*1e-9))
            require(time.monotonic_ns()<=deadline,'POST_LOCK_DEADLINE')
            require(rc==0,'CHILD_FAILED')
            rec['status']='PROCESS_EXITED_ZERO'
    except (Blocked,TimeoutError,subprocess.TimeoutExpired,OSError) as exc:
        rec.update(status='BLOCKED',reason=type(exc).__name__+':'+str(exc))
    finally:
        if proc is not None and proc.poll() is None:
            try:
                os.killpg(proc.pid,signal.SIGTERM)
                proc.wait(timeout=limits['term_grace_ns']*1e-9)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid,signal.SIGKILL)
                proc.wait(timeout=limits['exit_ns']*1e-9)
            except ProcessLookupError:
                proc.wait(timeout=limits['exit_ns']*1e-9)
        parent.close()
        child.close()
    rec.update(child_returncode=proc.returncode if proc else None,
               monotonic_end_ns=time.monotonic_ns())
    put(folder/'WATCHDOG_EXIT.json',rec)
    return rec

def main():
    from one_shot_executor import release
    parser=argparse.ArgumentParser();parser.add_argument('--ticket',type=Path);args=parser.parse_args()
    if not args.ticket or release.NATIVE_BUDGET!=1:
        print(json.dumps({'status':'ZERO_NATIVE_BUDGET','child_launches':0,'automatic_retry':False}))
        return 4 if args.ticket else 0
    ticket=json.loads(args.ticket.read_bytes())
    bundle=release.production_policy(ticket)
    limits=json.loads(POLICY.read_bytes())
    require(sha(POLICY.read_bytes())==POLICY_HASH and limits['max_inflight']==1 and limits['retries']==0,'WATCHDOG_POLICY_CHANGED')
    ledger=release.LEDGER
    require(ledger.resolve()==ledger and ledger.is_dir() and ledger.stat().st_uid==os.geteuid()
            and ledger.stat().st_mode & 0o077==0,'NATIVE_LEDGER')
    put(ledger/'WATCHDOG_ATTEMPT.json',dict(trial_id=release.NATIVE_TRIAL,bundle_hash=bundle,
            ticket_hash=sha(canonical(ticket)),one_launch=True,automatic_retry=False))
    rec=watch_child([sys.executable,'-B','-m','one_shot_executor.release','--ticket',str(args.ticket.resolve())],
                    ledger,limits,release.NATIVE_TRIAL,'NATIVE')
    print(json.dumps(rec))
    return 0 if rec['status']=='PROCESS_EXITED_ZERO' else 4
if __name__=='__main__':
    raise SystemExit(main())
