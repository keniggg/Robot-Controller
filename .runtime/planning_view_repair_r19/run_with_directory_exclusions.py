#!/usr/bin/python3
"""Mask the user's four excluded directories before running a task command."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import time

PROJECT = Path('/home/zhuyupei/alicia_wa_full')
MOUNT = Path('/media/zhuyupei/SanStand')
EVIDENCE = MOUNT/'实验记录/Robot-Controller/maintenance/planning_view_repair_20261027T071214Z'
EXCLUDED = [PROJECT/name for name in (
    'paper_innovation_validation_20261027', '新实验记录', '补充资料', '交接指令')]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--receipt', required=True)
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    command = args.command[1:] if args.command[:1] == ['--'] else args.command
    assert command and Path(command[0]).is_absolute()
    assert __debug__
    assert Path(args.receipt).name == args.receipt
    assert MOUNT.is_mount() and EVIDENCE.stat().st_dev == MOUNT.stat().st_dev
    base = EVIDENCE/'directory_exclusions'
    base.mkdir(exist_ok=True)
    empty = base/'empty'
    empty.mkdir(exist_ok=True)
    assert not empty.is_symlink() and not list(empty.iterdir())
    masked = []
    for path in EXCLUDED:
        # Only inspect the directory entry itself; never enumerate its contents.
        assert path.parent == PROJECT and not path.is_symlink() and path.is_dir()
        masked.extend(['--ro-bind', str(empty), str(path)])
    # Preserve /dev mount semantics for the nested native worker's private
    # --dev setup. An ordinary recursive root bind marks device mounts nodev.
    # The native worker still hides physical devices and enforces its guard.
    invocation = ['/usr/bin/bwrap', '--die-with-parent', '--new-session',
                  '--bind', '/', '/', '--dev-bind', '/dev', '/dev'] + masked + ['--'] + command
    value = dict(recorded_ns=time.time_ns(), excluded_subtrees=list(map(str, EXCLUDED)),
        replacement=str(empty), command=invocation,
        source=dict(path=str(Path(__file__).resolve()),
                    sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()),
        scope='private mount namespace; original excluded directories are not read or modified')
    raw = (json.dumps(value, ensure_ascii=False, indent=2)+'\n').encode()
    receipt = base/(args.receipt+'.json')
    with receipt.open('xb') as output:
        output.write(raw)
        output.flush()
        os.fsync(output.fileno())
    assert receipt.read_bytes() == raw
    os.execv(invocation[0], invocation)


if __name__ == '__main__':
    main()
