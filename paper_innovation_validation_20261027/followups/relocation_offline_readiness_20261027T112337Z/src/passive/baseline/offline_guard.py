"""Process-local offline test guard: forbid hardware imports/network/old writes."""
from pathlib import Path
import os
import stat
import sys


def install(output_root):
    root = Path(output_root).resolve()
    blocked = []
    forbidden = ('rospy', 'roslaunch', 'rosgraph', 'tf2_ros', 'pyrealsense2', 'torch', 'tensorflow', 'onnxruntime')
    def write_path(path, dir_fd=None):
        if isinstance(path, int):
            return  # Already opened stdout/stderr/file descriptors.
        p = Path(os.fsdecode(path))
        if not p.is_absolute() and isinstance(dir_fd, int) and dir_fd >= 0:
            p = Path(os.readlink('/proc/self/fd/' + str(dir_fd))) / p
        p = p.absolute()
        if p == Path('/dev/null') and stat.S_ISCHR(p.stat().st_mode):
            return  # Process-local output sink; never an experiment-data fallback.
        try:
            p.resolve().relative_to(root)
        except ValueError:
            blocked.append('write_outside_worker_root:' + str(p))
            raise PermissionError('offline worker may write only under its isolated external root: ' + str(p))
    def audit(event, args):
        if event == 'import' and any(args[0] == n or args[0].startswith(n + '.') for n in forbidden):
            blocked.append('forbidden_import:' + args[0])
            raise RuntimeError('offline guard refused hardware/model import: ' + args[0])
        if event in ('socket.__new__', 'socket.connect', 'socket.bind', 'subprocess.Popen', 'os.system', 'os.exec'):
            detail = (':' + repr(args[1])) if event == 'subprocess.Popen' else ''
            blocked.append(event + detail)
            # OS-style denial lets Python 3.8 platform/uuid treat its optional
            # local `uname -p` probe as unavailable. No process is created.
            raise PermissionError('offline guard refused external action: ' + event)
        if event == 'open':
            path, mode, flags = args
            if (isinstance(mode, str) and any(c in mode for c in 'wax+')) or flags & (os.O_WRONLY | os.O_RDWR | os.O_CREAT | os.O_TRUNC | os.O_APPEND):
                write_path(path)
        elif event == 'os.mkdir':
            write_path(args[0], args[2] if len(args) > 2 else None)
        elif event in ('os.remove', 'os.rmdir'):
            write_path(args[0], args[1] if len(args) > 1 else None)
        elif event in ('os.chmod', 'os.utime'):
            write_path(args[0], args[2] if len(args) > 2 else None)
        elif event in ('os.rename', 'os.link', 'os.symlink'):
            write_path(args[0], args[2] if len(args) > 2 else None)
            write_path(args[1], args[3] if len(args) > 3 else None)
    sys.dont_write_bytecode = True
    sys.addaudithook(audit)
    return blocked
