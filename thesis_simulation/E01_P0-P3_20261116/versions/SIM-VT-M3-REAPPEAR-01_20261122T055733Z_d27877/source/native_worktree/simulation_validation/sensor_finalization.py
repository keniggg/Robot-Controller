"""Bounded durable sealing after the sole physical owner has stopped.

Progress belongs to one run, sensor child and immutable stepping-finished
record. A heartbeat cannot renew the 15-second no-completed-work limit.
The 60-second absolute budget starts at physical completion, not at a retry.
"""
import json
import math
import os
from pathlib import Path
import time

from .evidence import reference, write_new

IDLE_SEC = 15.
ABSOLUTE_SEC = 60.
FIELDS = ('kind', 'run_id', 'sensor_pid', 'owner_real_steps',
          'owner_finished_monotonic_ns', 'owner_marker_sha256', 'idle_sec', 'absolute_sec')
PHASES = ('drained', 'enumerating', 'files', 'directories', 'completed', 'failed')


def read_record(path):
    path = Path(path)
    if path.is_symlink() or path.stat().st_size > 1024*1024:
        raise ValueError('bounded owned finalization record required')
    return json.loads(path.read_bytes())


def binding(output, run_id, sensor_pid=None):
    output = Path(output); marker_path = output/'stepping_finished.json'
    marker = read_record(marker_path)
    if sensor_pid is None:
        sensor_pid = read_record(output/'sensor_process/runtime.json')['pid']
    if (marker.get('kind') != 'mujoco_physical_stepping_finished'
            or marker.get('run_id') != run_id or not isinstance(run_id,str) or not run_id
            or type(sensor_pid) is not int or sensor_pid <= 0
            or type(marker.get('real_steps')) is not int or marker['real_steps'] < 0
            or type(marker.get('finished_monotonic_ns')) is not int
            or marker['finished_monotonic_ns'] <= 0):
        raise ValueError('sensor sealing owner binding differs')
    return dict(kind='sensor_post_step_seal_v1', run_id=run_id, sensor_pid=sensor_pid,
        owner_real_steps=marker['real_steps'],
        owner_finished_monotonic_ns=marker['finished_monotonic_ns'],
        owner_marker_sha256=reference(marker_path)['sha256'],
        idle_sec=IDLE_SEC, absolute_sec=ABSOLUTE_SEC)


def validate_binding(value):
    if (value.get('kind') != 'sensor_post_step_seal_v1'
            or not isinstance(value.get('run_id'),str) or not value['run_id']
            or type(value.get('sensor_pid')) is not int or value['sensor_pid'] <= 0
            or type(value.get('owner_real_steps')) is not int or value['owner_real_steps'] < 0
            or type(value.get('owner_finished_monotonic_ns')) is not int
            or value['owner_finished_monotonic_ns'] <= 0
            or type(value.get('owner_marker_sha256')) is not str
            or len(value['owner_marker_sha256']) != 64
            or any(c not in '0123456789abcdef' for c in value['owner_marker_sha256'])
            or type(value.get('idle_sec')) not in (int,float) or value['idle_sec'] != IDLE_SEC
            or type(value.get('absolute_sec')) not in (int,float) or value['absolute_sec'] != ABSOLUTE_SEC):
        raise ValueError('invalid post-step sealing contract')


class SealingWatchdog:
    def __init__(self, expected):
        validate_binding(expected)
        self.expected = {k:expected[k] for k in FIELDS}
        self.last_counts = (0,0,0)
        self.last_completed_ns = expected['owner_finished_monotonic_ns']
        self.totals = None
        self.phase_index = 0
        self.completed = False

    def check(self, progress, now_ns, last_real_steps=None):
        e = self.expected; origin = e['owner_finished_monotonic_ns']
        if type(now_ns) is not int or now_ns < origin:
            raise ValueError('finalization clock precedes physical completion')
        if last_real_steps is not None and (type(last_real_steps) is not int
                or last_real_steps > e['owner_real_steps']):
            raise ValueError('physical steps advanced during sensor sealing')
        if now_ns-origin > round(ABSOLUTE_SEC*1e9):
            raise TimeoutError('sensor_finalization_absolute_60s')
        if progress is not None:
            validate_binding(progress)
            if any(progress.get(k) != e[k] for k in FIELDS):
                raise ValueError('finalization progress owner/source binding differs')
            phase = progress.get('phase')
            if phase not in PHASES or PHASES.index(phase) < self.phase_index:
                raise ValueError('finalization phase reversed')
            if phase == 'failed':
                raise RuntimeError('sensor_durable_seal_failed: '+str(progress.get('error')))
            self.phase_index = PHASES.index(phase)
            observed = progress.get('observed_monotonic_ns')
            completed = progress.get('last_completed_monotonic_ns')
            if type(observed) is not int or not origin <= observed <= now_ns:
                raise ValueError('future or invalid finalization observation clock')
            keys = ('files_done','directories_done','bytes_done','total_files','total_directories')
            if any(type(progress.get(k)) is not int or progress[k] < 0 for k in keys):
                raise ValueError('invalid durable completion counts')
            counts = tuple(progress[k] for k in keys[:3])
            totals = (progress['total_files'],progress['total_directories'])
            if any(a < b for a,b in zip(counts,self.last_counts)):
                raise ValueError('durable completion count reset')
            if totals[1]:
                if self.totals is None: self.totals = totals
                if self.totals != totals or counts[0] > totals[0] or counts[1] > totals[1]:
                    raise ValueError('durable inventory or completed counts changed')
            elif phase not in ('drained','enumerating') or any(counts):
                raise ValueError('durable work precedes fixed inventory')
            increased = counts[0]+counts[1] > self.last_counts[0]+self.last_counts[1]
            if increased:
                if (type(completed) is not int or not self.last_completed_ns <= completed <= observed):
                    raise ValueError('completed work has invalid source clock')
                self.last_completed_ns = completed
            elif counts != self.last_counts or completed not in (None,self.last_completed_ns):
                raise ValueError('heartbeat cannot claim completed fsync progress')
            self.last_counts = counts
            if phase == 'completed' and (self.totals is None or counts[:2] != self.totals):
                raise ValueError('incomplete durable work cannot seal success')
            if phase == 'completed': self.completed = True
        if not self.completed and now_ns-self.last_completed_ns > round(IDLE_SEC*1e9):
            raise TimeoutError('sensor_finalization_no_completed_work_15s')
        return True


def observe(output, run_id, last_real_steps, now_ns=None, watchdog=None):
    """Validate snapshots against a post-read live clock or explicit fixture time."""
    output = Path(output); expected = binding(output, run_id)
    if watchdog is None: watchdog = SealingWatchdog(expected)
    elif watchdog.expected != expected: raise ValueError('physical completion binding changed')
    request = output/'sensor_process/seal_request.json'
    if request.exists():
        record=read_record(request)
        if any(record.get(k) != expected[k] for k in FIELDS):
            raise ValueError('sensor sealing request differs from actual owned child')
    path = output/'sensor_process/finalization_progress.json'
    progress = read_record(path) if path.exists() else None
    # The child may publish while these records are read. A clock sampled
    # before the reads can wrongly classify that real publication as future.
    if now_ns is None: now_ns = time.monotonic_ns()
    watchdog.check(progress, now_ns, last_real_steps)
    return watchdog


class SealProgress:
    def __init__(self, output, expected, *, clock=time.monotonic_ns):
        validate_binding(expected)
        if expected['sensor_pid'] != os.getpid():
            raise ValueError('only the owned sensor child may publish durable progress')
        self.output = Path(output); self.expected = {k:expected[k] for k in FIELDS}
        self.clock = clock; self.last_write_ns = 0; self.last_phase = None
        self.state = dict(phase='drained', files_done=0, directories_done=0, bytes_done=0,
            total_files=0,total_directories=0,last_completed_monotonic_ns=None)
        self._publish(force=True)

    def _publish(self, force=False):
        now = self.clock()
        if not force and now-self.last_write_ns < 250_000_000: return
        value = dict(self.expected, **self.state, observed_monotonic_ns=now)
        target = self.output/'finalization_progress.json'
        temporary = target.with_name('.finalization_progress.json.tmp')
        # The progress file is outside the enumerated render spool. This
        # publication deliberately adds no fsync to each completion callback.
        with temporary.open('wb') as f:
            f.write((json.dumps(value,ensure_ascii=False,allow_nan=False)+'\n').encode())
        os.replace(temporary,target); self.last_write_ns = now

    def update(self, state):
        phase = state['phase']; changed = phase != self.state['phase']
        self.state.update(state)
        self._publish(force=changed or phase == 'completed')

    def fail(self, error):
        self.state.update(phase='failed',error=dict(type=type(error).__name__,message=str(error)))
        self._publish(force=True)


def request_seal(output, run_id, sensor_pid, frames):
    expected = binding(output,run_id,sensor_pid)
    write_new(Path(output)/'sensor_process/seal_request.json', dict(expected,frames=frames))
    return expected


def completed_child_metrics(child, progress, frames):
    """A clean exit alone is not proof of durable completion."""
    if (type(frames) is not int or frames < 0 or not isinstance(child,dict)
            or not isinstance(progress,dict) or progress.get('phase') != 'completed'
            or any(type(progress.get(k)) is not int or progress[k] < 0
                for k in ('files_done','directories_done','bytes_done','total_files','total_directories'))
            or progress['files_done'] != progress['total_files']
            or progress['directories_done'] != progress['total_directories']
            or progress['total_directories'] < 1
            or type(child.get('frames')) is not int or child['frames'] != frames
            or 'failure' not in child or child['failure'] is not None
            or 'finalization_failure' not in child or child['finalization_failure'] is not None
            or type(child.get('physical_steps')) is not int or child['physical_steps'] != 0
            or type(child.get('blocked_step_attempts')) is not int or child['blocked_step_attempts'] != 0):
        raise ValueError('sensor clean exit lacks complete durable sealing evidence')
    metrics=child.get('final_metrics');remote=metrics.get('remote_render') if isinstance(metrics,dict) else None
    durable=remote.get('durability') if isinstance(remote,dict) else None
    if (not isinstance(durable,dict) or type(remote.get('frames')) is not int
            or remote['frames'] != frames or 'failure' not in remote or remote['failure'] is not None
            or durable.get('durability') != 'all_render_spool_files_and_directories_fsynced_before_history_result'
            or any(type(durable.get(k)) is not int or durable[k] < 0 for k in ('files','directories','bytes'))
            or type(durable.get('wall_sec')) not in (float,int) or not math.isfinite(durable['wall_sec'])
            or not 0 <= durable['wall_sec'] <= ABSOLUTE_SEC
            or durable['files'] != progress.get('files_done')
            or durable['directories'] != progress.get('directories_done')
            or durable['bytes'] != progress.get('bytes_done')):
        raise ValueError('sensor durable counts or timing do not match completion proof')
    return metrics
