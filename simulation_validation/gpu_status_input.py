"""Host-side delivery of actual CUDA heartbeats into one experiment's input spool.

Historical external inputs remain immutable. This delivers live data without
altering the import/input auditor or replacing the worker's receipt timestamp.
"""
from pathlib import Path

from .gpu_wire import atom, loads, sha
from .gpu_channel import load_session


def deliver(session_path, output):
    session_path=Path(session_path).resolve(strict=True)
    session=load_session(session_path);output=Path(output)
    if not output.is_dir():return False
    if (output.resolve(strict=True)!=output.absolute() or output.name!='physics'
            or output.parent.parent!=Path(session['experiment_root'])):
        raise ValueError('live CUDA status destination outside bound experiment')
    source=session_path.parent/'broker/worker_status.json'
    if source.is_symlink():raise ValueError('worker status symlink rejected')
    raw=source.read_bytes();status=loads(raw)
    if status.get('session_id')!=session['session_id']:raise ValueError('foreign live CUDA status')
    if status.get('status')=='ready' and status.get('expected_runtime')!=session['expected_runtime']:
        raise ValueError('live CUDA runtime differs')
    destination=output/'gpu_worker_status.json'
    if destination.is_symlink():raise ValueError('live status destination symlink rejected')
    # Use exact source bytes in the archive. Atomic publication preserves the
    # original monotonic timestamp; relay activity never refreshes worker age.
    snapshots=output/'gpu_health_snapshots';snapshots.mkdir(exist_ok=True)
    if snapshots.is_symlink():raise ValueError('live status archive symlink rejected')
    digest=sha(raw);snapshot=snapshots/(digest+'.json')
    if snapshot.exists():
        if snapshot.is_symlink() or snapshot.read_bytes()!=raw:raise ValueError('status evidence changed')
    else:
        with snapshot.open('xb') as stream:stream.write(raw)
    if destination.is_file() and loads(destination.read_bytes())==status:return False
    atom(destination,status)
    return True
