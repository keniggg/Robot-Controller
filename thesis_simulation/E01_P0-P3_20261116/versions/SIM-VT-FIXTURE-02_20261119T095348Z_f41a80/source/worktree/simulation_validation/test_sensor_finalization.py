"""Typed post-step sealing and actual file publication; no physical stepping."""
from copy import deepcopy
import json
import os
from pathlib import Path
import pytest

from .sensor_finalization import SealingWatchdog, SealProgress, observe, request_seal, completed_child_metrics


def contract():
    return dict(kind='sensor_post_step_seal_v1',run_id='owned-run',sensor_pid=os.getpid(),
        owner_real_steps=100,owner_finished_monotonic_ns=100_000_000_000,
        owner_marker_sha256='a'*64,idle_sec=15.,absolute_sec=60.)


def progress(files=1,dirs=0,done=106_000_000_000,now=107_000_000_000,phase='files'):
    return dict(contract(),phase=phase,files_done=files,directories_done=dirs,
        bytes_done=files*10,total_files=20,total_directories=2,
        last_completed_monotonic_ns=done,observed_monotonic_ns=now)


def test_completed_work_may_take_more_than_fifteen_seconds_but_not_sixty():
    watch=SealingWatchdog(contract())
    assert watch.check(progress(done=110_000_000_000,now=110_000_000_000),110_000_000_000,100)
    assert watch.check(progress(files=10,done=124_000_000_000,now=124_000_000_000),124_000_000_000,100)
    assert watch.check(progress(files=20,dirs=2,done=137_000_000_000,now=137_000_000_000,phase='completed'),137_000_000_000,100)
    assert watch.check(progress(files=20,dirs=2,done=137_000_000_000,now=159_000_000_000,phase='completed'),159_000_000_000,100)
    with pytest.raises(TimeoutError,match='absolute_60s'):
        watch.check(progress(files=20,dirs=2,done=137_000_000_000,now=160_000_000_001,phase='completed'),160_000_000_001,100)


def test_process_sealing_reserve_keeps_the_same_total_and_ordinary_policy():
    from .finalization_watchdog import closing_reserve
    assert closing_reserve(True,1700.)==60.
    assert 1700.-closing_reserve(True,1700.)==1640.
    assert closing_reserve(False,1700.)==10.
    assert closing_reserve(False,20.)==4.
    with pytest.raises(ValueError):closing_reserve(True,60.)


def test_repeated_heartbeat_does_not_renew_last_completed_work():
    watch=SealingWatchdog(contract());watch.check(progress(),107_000_000_000,100)
    same=progress(now=121_000_000_000)
    assert watch.check(same,121_000_000_000,100)
    same['observed_monotonic_ns']+=1
    with pytest.raises(TimeoutError,match='no_completed_work_15s'):
        watch.check(same,121_000_000_001,100)


@pytest.mark.parametrize('field,value',[
    ('run_id','another-run'),('sensor_pid',123456789),('owner_real_steps',101),
    ('owner_finished_monotonic_ns',99_000_000_000),('owner_marker_sha256','b'*64),
    ('kind','display-heartbeat'),('absolute_sec',61.),('idle_sec',16.)])
def test_wrong_owner_or_different_resource_contract_cannot_extend_wait(field,value):
    row=progress();row[field]=value
    with pytest.raises(ValueError,match='binding differs|invalid post-step sealing contract'):
        SealingWatchdog(contract()).check(row,107_000_000_000,100)


@pytest.mark.parametrize('fault',['reset','bytes_without_work','timestamp_without_work','future_observed','future_completion','extra_physics','phase_reversal','incomplete_success'])
def test_invalid_progress_cannot_mask_freeze_or_extra_physics(fault):
    watch=SealingWatchdog(contract());watch.check(progress(),107_000_000_000,100)
    row=progress(now=108_000_000_000);steps=100
    if fault=='reset':row['files_done']=0;row['bytes_done']=0
    elif fault=='bytes_without_work':row['bytes_done']+=1
    elif fault=='timestamp_without_work':row['last_completed_monotonic_ns']+=1
    elif fault=='future_observed':row['observed_monotonic_ns']=109_000_000_000
    elif fault=='future_completion':row['files_done']=2;row['last_completed_monotonic_ns']=109_000_000_000
    elif fault=='extra_physics':steps=101
    elif fault=='phase_reversal':row['phase']='drained'
    elif fault=='incomplete_success':row['phase']='completed'
    with pytest.raises(ValueError):watch.check(row,108_000_000_000,steps)


def test_missing_progress_has_a_finite_first_work_deadline():
    watch=SealingWatchdog(contract())
    with pytest.raises(TimeoutError,match='no_completed_work_15s'):
        watch.check(None,115_000_000_001,100)


def test_failed_durability_is_a_failure_even_with_fresh_counts():
    row=progress(phase='failed');row['error']=dict(type='OSError',message='injected fsync failure')
    with pytest.raises(RuntimeError,match='injected fsync failure'):
        SealingWatchdog(contract()).check(row,107_000_000_000,100)


def test_actual_progress_file_is_throttled_and_adds_no_fsync(tmp_path,monkeypatch):
    clock=[106_000_000_000]
    def forbidden_fsync(_):raise AssertionError('progress publication must not fsync')
    monkeypatch.setattr(os,'fsync',forbidden_fsync)
    publisher=SealProgress(tmp_path,contract(),clock=lambda:clock[0])
    row={k:v for k,v in progress(now=clock[0]).items() if k not in contract() and k!='observed_monotonic_ns'}
    publisher.update(row);path=tmp_path/'finalization_progress.json';before=path.read_bytes()
    clock[0]+=100_000_000;row.update(files_done=2,bytes_done=20,last_completed_monotonic_ns=clock[0]);publisher.update(row)
    assert path.read_bytes()==before
    clock[0]+=200_000_000;row.update(files_done=3,bytes_done=30,last_completed_monotonic_ns=clock[0]);publisher.update(row)
    actual=json.loads(path.read_bytes());assert actual['files_done']==3 and actual['sensor_pid']==os.getpid()


def test_completed_binding_is_rechecked_from_actual_owner_files(tmp_path):
    sensor=tmp_path/'sensor_process';sensor.mkdir()
    marker=dict(kind='mujoco_physical_stepping_finished',run_id='owned-run',real_steps=100,
                finished_monotonic_ns=100_000_000_000)
    (tmp_path/'stepping_finished.json').write_text(json.dumps(marker))
    (sensor/'runtime.json').write_text(json.dumps(dict(pid=os.getpid())))
    expected=request_seal(tmp_path,'owned-run',os.getpid(),4)
    p=progress();p.update(expected);(sensor/'finalization_progress.json').write_text(json.dumps(p))
    watch=observe(tmp_path,'owned-run',100,107_000_000_000)
    marker['real_steps']=101;(tmp_path/'stepping_finished.json').write_text(json.dumps(marker))
    with pytest.raises(ValueError,match='binding changed'):
        observe(tmp_path,'owned-run',101,108_000_000_000,watch)


def owned_seal_files(tmp_path):
    sensor=tmp_path/'sensor_process';sensor.mkdir()
    marker=dict(kind='mujoco_physical_stepping_finished',run_id='owned-run',real_steps=100,
                finished_monotonic_ns=100_000_000_000)
    (tmp_path/'stepping_finished.json').write_text(json.dumps(marker))
    (sensor/'runtime.json').write_text(json.dumps(dict(pid=os.getpid())))
    return sensor,request_seal(tmp_path,'owned-run',os.getpid(),4)


def test_live_observation_samples_clock_after_concurrent_progress_read(tmp_path,monkeypatch):
    from . import sensor_finalization as sealing
    sensor,expected=owned_seal_files(tmp_path)
    path=sensor/'finalization_progress.json'
    path.write_text(json.dumps(dict(progress(),**expected)))
    read=sealing.read_record;clock=[107_000_000_000];events=[]
    def concurrent_read(target):
        if Path(target)==path:
            # Deterministic child publication after the caller's old clock.
            clock[0]=108_000_000_000
            path.write_text(json.dumps(dict(progress(now=clock[0]),**expected)))
            events.append('progress_read')
        return read(target)
    def current_clock():
        events.append('clock')
        return clock[0]
    monkeypatch.setattr(sealing,'read_record',concurrent_read)
    monkeypatch.setattr(sealing.time,'monotonic_ns',current_clock)
    old_now=clock[0]
    with pytest.raises(ValueError,match='future or invalid finalization observation clock'):
        observe(tmp_path,'owned-run',100,old_now)
    assert events==['progress_read']  # Explicit fixture time remains exact.
    events.clear();clock[0]=old_now
    watch=observe(tmp_path,'owned-run',100)
    assert events==['progress_read','clock']
    assert watch.last_counts==(1,0,10)
    assert watch.last_completed_ns==106_000_000_000


def test_live_observation_still_rejects_genuinely_future_progress(tmp_path,monkeypatch):
    from . import sensor_finalization as sealing
    sensor,expected=owned_seal_files(tmp_path)
    row=dict(progress(now=108_000_000_001),**expected)
    (sensor/'finalization_progress.json').write_text(json.dumps(row))
    monkeypatch.setattr(sealing.time,'monotonic_ns',lambda:108_000_000_000)
    with pytest.raises(ValueError,match='future or invalid finalization observation clock'):
        observe(tmp_path,'owned-run',100)


@pytest.mark.parametrize('completed,limit,error',[
    (False,115_000_000_000,'no_completed_work_15s'),
    (True,160_000_000_000,'absolute_60s')])
def test_post_read_clock_keeps_exact_original_sealing_limits(tmp_path,monkeypatch,completed,limit,error):
    from . import sensor_finalization as sealing
    sensor,expected=owned_seal_files(tmp_path)
    if completed:
        row=dict(progress(files=20,dirs=2,phase='completed'),**expected)
        (sensor/'finalization_progress.json').write_text(json.dumps(row))
    clock=[limit]
    monkeypatch.setattr(sealing.time,'monotonic_ns',lambda:clock[0])
    watch=observe(tmp_path,'owned-run',100)
    clock[0]+=1
    with pytest.raises(TimeoutError,match=error):
        observe(tmp_path,'owned-run',100,watchdog=watch)


@pytest.mark.parametrize('fault',[None,'phase','child_failure','missing_finalization_failure',
    'missing_durability','count','physics','unfinished_inventory','missing_inventory',
    'bool_child_frames','missing_failure','nonfinite_wall'])
def test_clean_exit_requires_matching_actual_durability_and_child_summary(fault):
    row=progress(files=20,dirs=2,phase='completed')
    durable=dict(files=20,directories=2,bytes=200,wall_sec=2.,
        durability='all_render_spool_files_and_directories_fsynced_before_history_result')
    child=dict(frames=4,failure=None,finalization_failure=None,physical_steps=0,
        blocked_step_attempts=0,final_metrics=dict(remote_render=dict(frames=4,failure=None,durability=durable)))
    if fault=='phase':row['phase']='directories'
    elif fault=='child_failure':child['finalization_failure']=dict(message='injected close failure')
    elif fault=='missing_finalization_failure':del child['finalization_failure']
    elif fault=='missing_durability':child['final_metrics']['remote_render']['durability']=None
    elif fault=='count':durable['files']-=1
    elif fault=='physics':child['physical_steps']=1
    elif fault=='unfinished_inventory':row['total_files']+=1
    elif fault=='missing_inventory':del row['total_directories']
    elif fault=='bool_child_frames':child['frames']=True
    elif fault=='missing_failure':del child['failure']
    elif fault=='nonfinite_wall':durable['wall_sec']=float('nan')
    if fault is None:assert completed_child_metrics(child,row,4)==child['final_metrics']
    else:
        with pytest.raises(ValueError):completed_child_metrics(child,row,4)


@pytest.mark.parametrize('fault',[None,'missing_completion','unfinished_inventory','child_finalization_failure'])
def test_parent_close_rejects_a_zero_exit_without_durable_child_proof(tmp_path,monkeypatch,fault):
    """Exercise the real parent close on files, with an explicitly Mock child."""
    import io
    from . import sensor_process
    from .sensor_finalization import binding
    directory=tmp_path/'sensor_process';directory.mkdir()
    marker=dict(kind='mujoco_physical_stepping_finished',run_id='owned-run',real_steps=100,
                finished_monotonic_ns=100_000_000_000)
    (tmp_path/'stepping_finished.json').write_text(json.dumps(marker))
    (directory/'runtime.json').write_text(json.dumps(dict(pid=os.getpid())))
    row=progress(files=20,dirs=2,phase='completed');row.update(binding(tmp_path,'owned-run'))
    durable=dict(files=20,directories=2,bytes=200,wall_sec=2.,
        durability='all_render_spool_files_and_directories_fsynced_before_history_result')
    child=dict(frames=4,failure=None,finalization_failure=None,physical_steps=0,
        blocked_step_attempts=0,final_metrics=dict(remote_render=dict(frames=4,failure=None,durability=durable)))
    if fault=='missing_completion':row['phase']='directories'
    elif fault=='unfinished_inventory':row['total_files']+=1
    elif fault=='child_finalization_failure':child['finalization_failure']=dict(message='injected failure')
    (directory/'finalization_progress.json').write_text(json.dumps(row))
    (directory/'child_results.json').write_text(json.dumps(child))
    class ExitedMockChild:
        pid=os.getpid();returncode=0
        stdin=io.BytesIO();stdout=io.BytesIO()
        def poll(self):return self.returncode
    parent=sensor_process.SensorProcess.__new__(sensor_process.SensorProcess)
    parent.output=tmp_path;parent.directory=directory;parent.c=dict(manifest=dict(run_id='owned-run'))
    parent.process=ExitedMockChild();parent.stderr=io.BytesIO();parent.count=4
    parent.closed=False;parent.in_rpc=False;parent.failure=None;parent.last_metrics=None
    monkeypatch.setattr(sensor_process.time,'monotonic_ns',lambda:108_000_000_000)
    if fault is None:
        parent.close()
        assert parent.last_metrics==child['final_metrics']
    else:
        with pytest.raises(RuntimeError,match='did not close cleanly'):parent.close()
    result=json.loads((directory/'parent_results.json').read_bytes())
    assert result['returncode']==0 and result['failure'] is None
    assert (result['shutdown_error'] is None)==(fault is None)
    assert result['post_step_sealing_contract']['sensor_pid']==os.getpid()


def test_parent_close_does_not_seal_or_close_a_pending_exposure(tmp_path):
    from .sensor_process import SensorProcess
    parent=SensorProcess.__new__(SensorProcess)
    parent.closed=False;parent.in_rpc=True
    with pytest.raises(RuntimeError,match='exposure is pending'):parent.close()
    assert not parent.closed and not list(tmp_path.iterdir())
