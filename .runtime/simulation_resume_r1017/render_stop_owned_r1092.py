"""Host-only graceful stop of one bound render server; never group-stop fallback.

No files are written. The caller must save this returned independent receipt.
Only a confirmed same-invocation timeout after the single pidfd SIGTERM may
set fallback_safe. Scoping errors never authorize stopping a systemd unit.
"""
import ctypes
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import re
import select
import shlex
import signal
import subprocess
import sys
import time

MODULE = 'simulation_validation.render_broker'
PREFIX = ['/usr/bin/python3', '-B', '-s', '-m', MODULE, 'serve']
PROC_ROOT = Path('/proc')
CGROUP_MOUNTS = (('systemd', Path('/sys/fs/cgroup/systemd')),
                 ('unified', Path('/sys/fs/cgroup')),
                 ('unified', Path('/sys/fs/cgroup/unified')))


def _json(path, limit=1024*1024):
    if path.resolve(strict=True) != path.absolute() or path.stat().st_size > limit:
        raise ValueError('canonical bounded metadata required')
    raw = path.read_bytes()
    return json.loads(raw), hashlib.sha256(raw).hexdigest()


def _query_unit(unit, timeout):
    props = ('Id','LoadState','ActiveState','SubState','MainPID','ControlGroup',
             'ExecStart','InvocationID','Result')
    proc = subprocess.run(['systemctl','--user','show',unit,
                           *['--property='+name for name in props]],
                          capture_output=True, text=True, timeout=timeout)
    info = dict(line.split('=',1) for line in proc.stdout.splitlines() if '=' in line)
    if proc.returncode and info.get('LoadState') != 'not-found':
        raise RuntimeError('owned unit metadata unavailable')
    return info


def _flag(argv, name, value):
    return argv.count(name) == 1 and argv.index(name)+1 < len(argv) and argv[argv.index(name)+1] == str(value)


def _launcher(info, unit, session, output):
    if info.get('Id') != unit:
        raise ValueError('exact unit identity required')
    parts = re.findall(r'argv\[\]=(.*?)(?:\s+;|$)', info.get('ExecStart',''))
    if len(parts) != 1:
        raise ValueError('one reviewable ExecStart required')
    argv = shlex.split(parts[0])
    prefixes = (['/usr/bin/python3','-B','-m',MODULE,'run'],
                ['/usr/bin/python3','-B','-s','-m',MODULE,'run'])
    if not any(argv[:len(prefix)] == prefix for prefix in prefixes):
        raise ValueError('exact render launcher module required')
    if not _flag(argv,'--session',session) or not _flag(argv,'--output',output):
        raise ValueError('ExecStart session/output ownership differs')
    return argv


def _cgroup(info, unit):
    cg = info.get('ControlGroup','')
    if (not cg.startswith('/') or '..' in Path(cg).parts
            or not cg.endswith('/'+unit)):
        raise ValueError('exact owned unit cgroup required')
    for kind, mount in CGROUP_MOUNTS:
        base = mount/cg.lstrip('/')
        if base.is_dir():
            if base.resolve(strict=True) != base.absolute():
                raise ValueError('cgroup symlink forbidden')
            st = base.stat()
            return kind, base, (st.st_dev,st.st_ino)
    raise ValueError('owned cgroup not present')


def _pids(base, inode):
    if not base.exists(): return []
    st = base.stat()
    if (st.st_dev,st.st_ino) != inode:
        raise ValueError('owned cgroup inode changed')
    pids = set(); directories = 0
    for current, dirs, files in os.walk(base, followlinks=False):
        directories += 1
        if directories > 128 or any((Path(current)/d).is_symlink() for d in dirs):
            raise ValueError('bounded non-symlink owned cgroup required')
        if 'cgroup.procs' not in files: continue
        try: values = (Path(current)/'cgroup.procs').read_text().split()
        except FileNotFoundError: continue
        for value in values:
            if not value.isdigit() or not 1 < int(value) < 2**31:
                raise ValueError('valid owned cgroup PID required')
            pids.add(int(value))
        if len(pids) > 256: raise ValueError('bounded render cgroup required')
    return sorted(pids)


def _start(pid):
    fields = (PROC_ROOT/str(pid)/'stat').read_text().rsplit(')',1)[1].split()
    return int(fields[19])


def _identity(pid, kind, cg):
    proc = PROC_ROOT/str(pid); before = _start(pid)
    argv = [part.decode('utf-8') for part in (proc/'cmdline').read_bytes().split(b'\0') if part]
    memberships = []
    for row in (proc/'cgroup').read_text().splitlines():
        _, controllers, path = row.split(':',2)
        if (kind == 'systemd' and 'name=systemd' in controllers.split(',')) or (kind == 'unified' and controllers == ''):
            memberships.append(path)
    if not any(path == cg or path.startswith(cg+'/') for path in memberships):
        raise ValueError('PID left owned cgroup')
    if proc.stat().st_uid != os.getuid() or _start(pid) != before:
        raise ValueError('owned PID uid/starttime changed')
    executable = os.readlink(proc/'exe')
    return dict(pid=pid,starttime=before,argv=argv,executable=executable,
                memberships=memberships,uid=proc.stat().st_uid)


def _pidfd_open(pid):
    if hasattr(os,'pidfd_open'): return os.pidfd_open(pid,0)
    if platform.machine() not in ('x86_64','aarch64'):
        raise RuntimeError('reviewed pidfd syscall ABI unavailable; no numeric-PID fallback')
    libc = ctypes.CDLL(None,use_errno=True); libc.syscall.restype = ctypes.c_long
    fd = libc.syscall(ctypes.c_long(434),ctypes.c_int(pid),ctypes.c_uint(0))
    if fd < 0: raise OSError(ctypes.get_errno(),'pidfd_open failed')
    return int(fd)


def _pidfd_send(fd):
    if hasattr(signal,'pidfd_send_signal'):
        signal.pidfd_send_signal(fd,signal.SIGTERM,None,0); return
    if platform.machine() not in ('x86_64','aarch64'):
        raise RuntimeError('reviewed pidfd syscall ABI unavailable')
    libc = ctypes.CDLL(None,use_errno=True); libc.syscall.restype = ctypes.c_long
    result = libc.syscall(ctypes.c_long(424),ctypes.c_int(fd),ctypes.c_int(signal.SIGTERM),
                          ctypes.c_void_p(),ctypes.c_uint(0))
    if result < 0: raise OSError(ctypes.get_errno(),'pidfd_send_signal failed')


def _pidfd_exited(fd):
    poll = select.poll(); poll.register(fd,select.POLLIN)
    return bool(poll.poll(0))


def _pidfd_close(fd): os.close(fd)


def _summaries(output):
    values = {}; refs = {}
    for name in ('results.json','http_phase_trace_status.json','launcher_result.json'):
        path = output/name
        if not path.exists(): return None
        values[name], refs[name] = _json(path)
    result = values['results.json']; trace = values['http_phase_trace_status.json']
    if (result.get('physical_steps') != 0 or result.get('complete_task_trials') != 0
            or type(result.get('frames_received')) is not int
            or type(trace.get('complete')) is not bool
            or values['launcher_result.json'].get('returncode') != 0):
        raise ValueError('owned shutdown summaries do not prove normal zero-step launcher exit')
    return dict(values=values,sha256=refs)


def stop_render_owned(unit, session_path, output_path, timeout_sec=8.):
    began = time.monotonic(); result = dict(complete=False,fallback_safe=False,
        signal_sent=False,unit=unit,phase='scope',errors=[],pid=None,starttime=None)
    fd = None; pinned = None; summaries = None; remaining_pids = []
    try:
        if (sys.platform != 'linux' or os.environ.get('INTEGRATED_SANDBOX') == '1'
                or os.environ.get('SIMULATION_RENDER_BROKER') == '1'):
            raise RuntimeError('host-only render shutdown helper required')
        if (type(timeout_sec) not in (int,float) or not math.isfinite(timeout_sec)
                or not 0 < timeout_sec <= 8):
            raise ValueError('positive shutdown budget of at most eight seconds required')
        deadline = began+timeout_sec
        def query():
            left = deadline-time.monotonic()
            if left <= 0: raise TimeoutError('shutdown metadata budget elapsed')
            return _query_unit(unit,min(2.,left))
        if not isinstance(unit,str) or not re.fullmatch(r'simulation-render-data-r[0-9]+[a-z]?\.service',unit):
            raise ValueError('explicit simulation render-data unit required')
        session = Path(session_path).absolute(); output = Path(output_path).absolute()
        if (session.resolve(strict=True) != session or output.resolve(strict=True) != output
                or output != session.parent/'broker'
                or any(c.isspace() or c in '\\;\"\'' for c in str(session)+str(output))):
            raise ValueError('canonical unambiguous session-owned broker paths required')
        session_value, session_sha = _json(session)
        if (session_value.get('kind') != 'isolated_windows_rgbd_render'
                or session_value.get('physics_owner') != 'Ubuntu'
                or not re.fullmatch(r'render-[0-9a-f]{32}',session_value.get('session_id',''))):
            raise ValueError('isolated render session identity required')
        command, command_sha = _json(output/'command.json')
        argv = command.get('argv',[])
        starts = [i for i in range(len(argv)) if argv[i:i+len(PREFIX)] == PREFIX]
        if len(starts) != 1: raise ValueError('one frozen serve command required')
        expected = argv[starts[0]:]
        if not _flag(expected,'--session',session) or not _flag(expected,'--output',output):
            raise ValueError('frozen serve command session/output differs')
        info = query(); launcher = _launcher(info,unit,session,output)
        invocation = info.get('InvocationID','')
        if (info.get('ActiveState') != 'active'
                or not re.fullmatch(r'[0-9a-f]{32}',invocation)):
            raise ValueError('one active invocation required')
        kind, base, inode = _cgroup(info,unit); cg = info['ControlGroup']
        pinned = dict(invocation_id=invocation,cgroup=cg,cgroup_inode=list(inode),
                      session_sha256=session_sha,command_sha256=command_sha)
        candidates = []
        for pid in _pids(base,inode):
            try: candidate = _identity(pid,kind,cg)
            except (FileNotFoundError,ProcessLookupError): continue
            if candidate['argv'] == expected: candidates.append(candidate)
        if len(candidates) != 1: raise ValueError('exactly one owned render serve PID required')
        candidate = candidates[0]; pid = candidate['pid']
        if pid == os.getpid() or candidate['executable'] != str(Path('/usr/bin/python3').resolve(strict=True)):
            raise ValueError('exact owned Python executable required')
        result.update(pid=pid,starttime=candidate['starttime'],ownership=pinned)
        fd = _pidfd_open(pid)
        again = query()
        if (again.get('InvocationID') != invocation or again.get('ControlGroup') != cg
                or _launcher(again,unit,session,output) != launcher
                or pid not in _pids(base,inode) or _identity(pid,kind,cg) != candidate
                or _json(session)[1] != session_sha
                or _json(output/'command.json')[1] != command_sha):
            raise ValueError('unit/PID/source ownership changed before signal')
        result['phase'] = 'pidfd_sigterm'
        if time.monotonic() >= deadline: raise TimeoutError('budget elapsed before signal')
        _pidfd_send(fd); result['signal_sent'] = True; result['phase'] = 'wait_owned_exit'
        current = again
        def timed_out():
            result.update(phase='confirmed_owned_wait_timeout',unit_after=current,
                          fallback_requires_invocation_revalidation=True)
            result['fallback_safe'] = bool(current.get('ActiveState') == 'active'
                and current.get('InvocationID') == invocation and current.get('ControlGroup') == cg)
            result['errors'].append(dict(type='TimeoutError',message='owned graceful shutdown budget elapsed'))
        while True:
            if time.monotonic() >= deadline:
                timed_out(); break
            remaining_pids = _pids(base,inode)
            summaries = _summaries(output)
            try: current = query()
            except (TimeoutError,subprocess.TimeoutExpired):
                if time.monotonic() < deadline: raise
                timed_out(); break
            current_invocation = current.get('InvocationID','')
            terminal = current.get('LoadState') == 'not-found' or current.get('ActiveState') == 'inactive'
            if current_invocation and current_invocation != invocation:
                raise ValueError('unit invocation changed after signal')
            if not terminal:
                if (current.get('ControlGroup') != cg or current_invocation != invocation
                        or _launcher(current,unit,session,output) != launcher):
                    raise ValueError('unit ownership changed after signal')
            if not remaining_pids and _pidfd_exited(fd) and terminal and summaries is not None:
                result.update(complete=True,phase='complete',unit_after=current,summaries=summaries)
                break
            if time.monotonic() >= deadline:
                timed_out(); break
            time.sleep(min(.05,max(0.,deadline-time.monotonic())))
    except Exception as exc:
        result['errors'].append(dict(type=type(exc).__name__,message=str(exc)[:600]))
        result['fallback_safe'] = False
    finally:
        if fd is not None:
            try: _pidfd_close(fd)
            except OSError as exc:
                result['complete'] = False
                result['errors'].append(dict(type=type(exc).__name__,message='pidfd close failed'))
        result.update(wall_sec=time.monotonic()-began,remaining_owned_pids=remaining_pids,
                      systemctl_stop_called=False,numeric_pid_signal_fallback=False)
    return result
