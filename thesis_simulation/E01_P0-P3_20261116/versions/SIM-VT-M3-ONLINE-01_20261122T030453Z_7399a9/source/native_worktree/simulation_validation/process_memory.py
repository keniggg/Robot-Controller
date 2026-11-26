"""Explicit process-local memory-page comparison; no host policy writes."""
import ctypes
import os
from pathlib import Path

from .evidence import write_new


def thp_disabled():
    libc = ctypes.CDLL(None, use_errno=True)
    value = libc.prctl(42, 0, 0, 0, 0)  # PR_GET_THP_DISABLE, local Linux header.
    if value < 0:
        raise OSError(ctypes.get_errno(), 'cannot read this process THP policy')
    return value


def configure(policy, output):
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('memory-page comparison requires kernel isolation')
    if policy not in ('default', 'no_thp'):
        raise ValueError('unknown process memory policy')
    before = thp_disabled()
    if policy == 'no_thp':
        libc = ctypes.CDLL(None, use_errno=True)
        if libc.prctl(41, 1, 0, 0, 0) != 0:  # PR_SET_THP_DISABLE
            raise OSError(ctypes.get_errno(), 'cannot set private THP policy')
    after = thp_disabled()
    if after != (1 if policy == 'no_thp' else before):
        raise RuntimeError('private memory policy readback differs')
    return write_new(Path(output)/'process_memory.json', dict(
        policy=policy, pid=os.getpid(), thp_disabled_before=before,
        thp_disabled_after=after, scope='this process and its descendants only',
        global_policy_written=False, other_processes_modified=False,
        numerical_values_or_deadlines_changed=False))
