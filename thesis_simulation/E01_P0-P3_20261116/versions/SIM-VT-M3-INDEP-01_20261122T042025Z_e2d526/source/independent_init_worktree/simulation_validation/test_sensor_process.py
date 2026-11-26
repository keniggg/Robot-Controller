"""Negative handoff contracts; no physical dynamics or hardware."""
from copy import deepcopy
import hashlib
import json
import time
from types import SimpleNamespace

import numpy as np
import pytest

from .sensor_process import block_steps,restore_snapshot,validate_result,bound_fault,camera_options
from .test_pipelined_rgbd import FakeMj,state


def fixture():
    data=state(.068,7.);raw=data.state.tobytes();epoch=1_000_000_000
    manifest=dict(state_size=3,run_id='constructed',model_sha256='a'*64)
    context=dict(mj=FakeMj,np=np,model=None,spec=8191,manifest=manifest)
    identity=dict(frame_index=0,cycle=0,sequence=34,simulation_time_sec=.068,
                  stamp_ns=epoch+68_000_000,state_sha256=hashlib.sha256(raw).hexdigest(),
                  run_id=manifest['run_id'],model_sha256=manifest['model_sha256'])
    request=dict(operation='capture',index=1,wire_sequence=1,identity=identity,
                 capture_monotonic_ns=time.monotonic_ns())
    return context,data,raw,epoch,request


@pytest.mark.parametrize('fault',['index','wire_sequence','frame_index','model','raw','hash','stamp','time','future_clock','missing_clock','nan'])
def test_invalid_capture_rejected_before_camera(fault):
    c,data,raw,epoch,r=fixture()
    if fault in ('index','wire_sequence'):r[fault]+=1
    elif fault=='frame_index':r['identity']['frame_index']+=1
    elif fault=='model':r['identity']['model_sha256']='b'*64
    elif fault=='raw':raw=raw[:-1]
    elif fault=='hash':r['identity']['state_sha256']='c'*64
    elif fault=='stamp':r['identity']['stamp_ns']+=1
    elif fault=='time':r['identity']['simulation_time_sec']+=.002
    elif fault=='future_clock':r['capture_monotonic_ns']=time.monotonic_ns()+10**10
    elif fault=='missing_clock':del r['capture_monotonic_ns']
    elif fault=='nan':
        raw=np.array([.068,0.,np.nan]).tobytes();r['identity']['state_sha256']=hashlib.sha256(raw).hexdigest()
    with pytest.raises(ValueError):restore_snapshot(c,data,r,raw,0,epoch)


def test_valid_capture_preserves_every_state_byte():
    c,data,raw,epoch,r=fixture();data.state[:]=9
    restored=restore_snapshot(c,data,r,raw,0,epoch)
    assert restored.tobytes()==raw and data.state.tobytes()==raw


@pytest.mark.parametrize('fault',['sequence','state','stamp','cycle','model','time','error','missing_latest'])
def test_reply_mismatch_rejected_before_publication(fault):
    _,_,_,_,r=fixture()
    reply=dict(index=1,wire_sequence=1,identity=deepcopy(r['identity']),
               latest=deepcopy(r['identity']),error=None)
    if fault=='sequence':reply['wire_sequence']=2
    elif fault=='state':reply['identity']['state_sha256']='c'*64
    elif fault=='stamp':reply['identity']['stamp_ns']+=1
    elif fault=='cycle':reply['latest']['cycle']+=1
    elif fault=='model':reply['latest']['model_sha256']='c'*64
    elif fault=='time':reply['latest']['simulation_time_sec']+=.002
    elif fault=='error':reply['error']=dict(message='constructed decoder failure')
    elif fault=='missing_latest':del reply['latest']
    with pytest.raises((ValueError,RuntimeError,KeyError)):validate_result(reply,r)


def test_all_mujoco_step_entrypoints_block_and_count_attempts():
    mj=SimpleNamespace();blocked=block_steps(mj)
    for name in ('mj_step','mj_step1','mj_step2'):
        with pytest.raises(RuntimeError,match='cannot step'):getattr(mj,name)(None,None)
    assert blocked==[3]


def fault_file(tmp_path):
    path=tmp_path/'fault.json'
    config=dict(schema=1,kind='uncalibrated_depth_stress',seed=20261106,
        gaussian_sigma_m=0.,dropout_fraction=.5,dropout_block_size_px=16,dropout_hold_frames=300)
    path.write_text(json.dumps(config))
    return path,config


def test_clean_camera_options_are_unchanged():
    cfg=dict(sample_hz=15.,record_sensor_stream=True,render_session='bound-session')
    before=deepcopy(cfg)
    assert bound_fault()==(None,None)
    assert camera_options(cfg)==before and cfg==before


def test_fault_is_bound_before_child_and_preserves_declared_configuration(tmp_path):
    path,config=fault_file(tmp_path);binding,fault=bound_fault(path)
    cfg=dict(sample_hz=15.,record_sensor_stream=True,render_session='bound-session',sensor_fault=binding)
    before=deepcopy(cfg);options=camera_options(cfg)
    assert fault.config==config and cfg==before
    assert options==dict(sample_hz=15.,record_sensor_stream=True,
                         render_session='bound-session',sensor_fault=path)


@pytest.mark.parametrize('field,value',[
    ('object_pose',[0.,0.,0.]),('target_mask','private'),('task_phase','approach'),
    ('stamp_ns',123),('dropout_fraction',.51),('dropout_hold_frames',301),('seed',True)])
def test_private_or_invalid_fault_fields_rejected_on_both_sides(tmp_path,field,value):
    from .evidence import reference
    path,config=fault_file(tmp_path);config[field]=value;path.write_text(json.dumps(config))
    with pytest.raises(ValueError):bound_fault(path)
    cfg=dict(sample_hz=15.,record_sensor_stream=True,render_session='bound-session',sensor_fault=reference(path))
    with pytest.raises(ValueError):camera_options(cfg)


def test_changed_fault_file_rejected_by_child_binding(tmp_path):
    path,config=fault_file(tmp_path);binding,_=bound_fault(path)
    config['seed']+=1;path.write_text(json.dumps(config))
    cfg=dict(sample_hz=15.,record_sensor_stream=True,render_session='bound-session',sensor_fault=binding)
    with pytest.raises(ValueError):camera_options(cfg)


@pytest.mark.parametrize('record',[False,None,1,'true'])
def test_derivative_requires_explicit_dual_recording(tmp_path,record):
    path,_=fault_file(tmp_path);binding,_=bound_fault(path)
    cfg=dict(sample_hz=15.,record_sensor_stream=record,render_session='bound-session',sensor_fault=binding)
    with pytest.raises(ValueError):camera_options(cfg)


@pytest.mark.parametrize('future',[False,True])
def test_parent_close_reads_concurrent_progress_before_sampling_clock(tmp_path,monkeypatch,future):
    """Mock child publishes during each live observation; no process is started."""
    import io
    import os
    from pathlib import Path
    from . import sensor_finalization as sealing
    from .sensor_process import SensorProcess
    directory=tmp_path/'sensor_process';directory.mkdir()
    marker=dict(kind='mujoco_physical_stepping_finished',run_id='owned-run',real_steps=100,
                finished_monotonic_ns=100_000_000_000)
    (tmp_path/'stepping_finished.json').write_text(json.dumps(marker))
    (directory/'runtime.json').write_text(json.dumps(dict(pid=os.getpid())))
    row=dict(sealing.binding(tmp_path,'owned-run'),phase='completed',files_done=20,
        directories_done=2,bytes_done=200,total_files=20,total_directories=2,
        last_completed_monotonic_ns=106_000_000_000,observed_monotonic_ns=107_000_000_000)
    path=directory/'finalization_progress.json';path.write_text(json.dumps(row))
    durable=dict(files=20,directories=2,bytes=200,wall_sec=2.,
        durability='all_render_spool_files_and_directories_fsynced_before_history_result')
    child=dict(frames=4,failure=None,finalization_failure=None,physical_steps=0,
        blocked_step_attempts=0,final_metrics=dict(remote_render=dict(frames=4,failure=None,durability=durable)))
    (directory/'child_results.json').write_text(json.dumps(child))
    class MockChild:
        pid=os.getpid();returncode=None;killed=False
        def __init__(self):self.stdin=io.BytesIO();self.stdout=io.BytesIO()
        def poll(self):return self.returncode
        def wait(self,timeout=None):
            if self.returncode is None:self.returncode=0
            return self.returncode
        def kill(self):self.killed=True;self.returncode=-9
    parent=SensorProcess.__new__(SensorProcess)
    parent.output=tmp_path;parent.directory=directory;parent.c=dict(manifest=dict(run_id='owned-run'))
    parent.process=MockChild();parent.stderr=io.BytesIO();parent.count=4
    parent.closed=False;parent.in_rpc=False;parent.failure=None;parent.last_metrics=None
    clock=[107_000_000_000];reads=[];read=sealing.read_record
    def concurrent_read(target):
        if Path(target)==path:
            clock[0]+=1_000_000
            row['observed_monotonic_ns']=clock[0]+int(future)
            path.write_text(json.dumps(row));reads.append(clock[0])
        return read(target)
    monkeypatch.setattr(sealing,'read_record',concurrent_read)
    monkeypatch.setattr(sealing.time,'monotonic_ns',lambda:clock[0])
    if future:
        with pytest.raises(RuntimeError,match='did not close cleanly'):parent.close()
        assert parent.process.killed
    else:
        parent.close()
        assert not parent.process.killed and len(reads)>=2
        assert parent.last_metrics==child['final_metrics']
    result=json.loads((directory/'parent_results.json').read_text())
    assert (result['shutdown_error'] is None)==(not future)
    if future:assert 'future or invalid finalization observation clock' in result['shutdown_error']
