"""Atomic transient render messages with an explicit durable flush before qualification seal."""
import os
from pathlib import Path
import time
import uuid

from .gpu_wire import dumps


def publish(path,value):
    """Close and rename a complete message; no per-message fsync on the capture path."""
    path=Path(path);temporary=path.with_name('.'+path.name+'.'+uuid.uuid4().hex)
    try:
        with temporary.open('xb') as f:f.write(dumps(value)+b'\n')
        temporary.replace(path)
    finally:
        if temporary.exists():temporary.unlink()


def flush(root, progress=None):
    """Flush all accumulated bytes and directory entries; any failure aborts sealing."""
    root=Path(root).resolve(strict=True);count=0;total=0;directories=[];files=[]
    if progress:progress(dict(phase='enumerating',files_done=0,directories_done=0,
        bytes_done=0,total_files=0,total_directories=0,last_completed_monotonic_ns=None))
    for path in sorted(root.rglob('*')):
        if path.is_symlink():raise ValueError('render spool symlink forbidden')
        if path.is_file():
            files.append(path)
        elif path.is_dir():directories.append(path)
        else:raise ValueError('regular render spool files/directories required')
    completed_ns=None;directory_count=0
    def report(phase):
        if progress:progress(dict(phase=phase,files_done=count,directories_done=directory_count,
            bytes_done=total,total_files=len(files),total_directories=len(directories)+1,
            last_completed_monotonic_ns=completed_ns))
    report('files')
    for path in files:
        with path.open('rb') as f:os.fsync(f.fileno())
        count+=1;total+=path.stat().st_size;completed_ns=time.monotonic_ns();report('files')
    report('directories')
    for path in sorted(directories,key=lambda p:len(p.parts),reverse=True)+[root]:
        fd=os.open(str(path),os.O_RDONLY|os.O_DIRECTORY)
        try:os.fsync(fd)
        finally:os.close(fd)
        directory_count+=1;completed_ns=time.monotonic_ns();report('directories')
    report('completed')
    return dict(files=count,bytes=total,directories=len(directories)+1,
                durability='all_render_spool_files_and_directories_fsynced_before_history_result')
