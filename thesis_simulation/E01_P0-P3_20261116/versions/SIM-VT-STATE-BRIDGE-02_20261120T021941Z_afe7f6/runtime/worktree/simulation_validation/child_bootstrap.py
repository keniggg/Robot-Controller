"""Native syscall deny layer installed before importing production algorithms."""
import ctypes
import errno
import json
import os
from pathlib import Path
import runpy
import sys


def install_seccomp():
    if (os.environ.get('INTEGRATED_SANDBOX') != '1'
            or os.readlink('/proc/self/ns/net') == os.environ.get('INTEGRATED_HOST_NET_NS')):
        raise RuntimeError('private kernel namespace required')
    libc = ctypes.CDLL('libc.so.6', use_errno=True)
    if libc.prctl(38, 1, 0, 0, 0) != 0:  # PR_SET_NO_NEW_PRIVS
        raise OSError(ctypes.get_errno(), 'cannot set NO_NEW_PRIVS')
    lib = ctypes.CDLL('libseccomp.so.2', use_errno=True)
    lib.seccomp_init.argtypes = [ctypes.c_uint32]
    lib.seccomp_init.restype = ctypes.c_void_p
    lib.seccomp_syscall_resolve_name.argtypes = [ctypes.c_char_p]
    lib.seccomp_syscall_resolve_name.restype = ctypes.c_int
    lib.seccomp_rule_add.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_int, ctypes.c_uint]
    lib.seccomp_load.argtypes = [ctypes.c_void_p]
    lib.seccomp_release.argtypes = [ctypes.c_void_p]
    context = lib.seccomp_init(0x7fff0000)  # SCMP_ACT_ALLOW; explicit denials below.
    if not context:
        raise RuntimeError('seccomp context unavailable; no fallback')
    denied = ('socket', 'socketpair', 'connect', 'bind', 'listen', 'accept', 'accept4',
              'sendto', 'sendmsg', 'sendmmsg', 'setns', 'unshare', 'mount', 'umount2',
              'ptrace', 'process_vm_writev', 'open_by_handle_at', 'bpf', 'io_uring_setup')
    try:
        for name in denied:
            number = lib.seccomp_syscall_resolve_name(name.encode())
            if number < 0 or lib.seccomp_rule_add(context, 0x00050000 | errno.EPERM, number, 0) != 0:
                raise RuntimeError('cannot deny native syscall ' + name)
        if lib.seccomp_load(context) != 0:
            raise RuntimeError('cannot load seccomp; no fallback')
    finally:
        lib.seccomp_release(context)
    Path(os.environ['SIMULATION_VALIDATION_OUTPUT'], 'seccomp.json').write_text(
        json.dumps(dict(installed=True, no_new_privs=True, denied=list(denied),
                        network_syscalls_permitted=False), indent=2) + '\n')


def main():
    install_seccomp()
    args = sys.argv[1:]
    if not args:
        raise ValueError('missing isolated Python target')
    sys.argv = args
    if args[0] == '-m':
        sys.argv = args[1:]
        runpy.run_module(args[1], run_name='__main__', alter_sys=True)
    elif args[0] == '-c':
        sys.argv = ['-c'] + args[2:]
        exec(compile(args[1], '<isolated-command>', 'exec'), {'__name__': '__main__'})
    else:
        runpy.run_path(args[0], run_name='__main__')


if __name__ == '__main__':
    main()

