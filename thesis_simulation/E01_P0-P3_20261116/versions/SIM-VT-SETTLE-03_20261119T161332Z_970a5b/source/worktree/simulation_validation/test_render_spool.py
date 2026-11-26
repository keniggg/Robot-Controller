"""Atomic visibility and explicit durable-seal failure checks, no physical execution."""
import threading
import time
from copy import deepcopy
import os
import stat

import pytest

from .gpu_wire import atom, dumps, loads
from . import render_spool


def test_transient_publication_still_exact_and_atomic(tmp_path,monkeypatch):
    target=tmp_path/'response.json';atom(target,{'old':True});old=target.read_bytes()
    import pathlib
    replace=pathlib.Path.replace;observed=[]
    def observe(self,destination):
        if self.parent==tmp_path:
            observed.append((target.read_bytes(),self.read_bytes()))
        return replace(self,destination)
    monkeypatch.setattr(pathlib.Path,'replace',observe)
    value={'new':[1,2,3],'source_stamp_ns':1794361000000000001}
    render_spool.publish(target,value)
    assert observed==[(old,dumps(value)+b'\n')]
    assert target.read_bytes()==dumps(value)+b'\n' and len(list(tmp_path.iterdir()))==1


def test_failed_publication_preserves_previous_complete_message(tmp_path,monkeypatch):
    target=tmp_path/'response.json';atom(target,{'old':True});before=target.read_bytes()
    import pathlib
    def fail(*_):raise OSError('injected rename failure')
    monkeypatch.setattr(pathlib.Path,'replace',fail)
    with pytest.raises(OSError):render_spool.publish(target,{'new':True})
    assert target.read_bytes()==before and len(list(tmp_path.iterdir()))==1


def test_flush_covers_frames_and_directory_entries(tmp_path):
    frame=tmp_path/'000000';frame.mkdir();render_spool.publish(frame/'request.json',{'id':1})
    render_spool.publish(frame/'response.json',{'id':1});render_spool.publish(tmp_path/'closed.json',{})
    before={str(p.relative_to(tmp_path)):p.read_bytes() for p in tmp_path.rglob('*') if p.is_file()}
    result=render_spool.flush(tmp_path)
    assert result['files']==3 and result['directories']==2
    assert all((tmp_path/n).read_bytes()==raw for n,raw in before.items())


def test_flush_failure_propagates_through_channel_close(tmp_path,monkeypatch):
    from .test_render_channel import make_channel
    from . import render_channel
    channel,_=make_channel(tmp_path)
    def fail(_):raise OSError('injected durable flush failure')
    monkeypatch.setattr(render_channel,'durable_flush',fail)
    with pytest.raises(OSError,match='durable flush'):channel.close()
    assert channel.durability is None


def test_progress_counts_only_actual_successful_file_and_directory_fsync(tmp_path,monkeypatch):
    frame=tmp_path/'000000';frame.mkdir()
    (frame/'request.json').write_bytes(b'first immutable bytes')
    (frame/'response.json').write_bytes(b'second immutable bytes')
    before={str(p.relative_to(tmp_path)):p.read_bytes() for p in tmp_path.rglob('*') if p.is_file()}
    original=os.fsync;completed=[];observed=[]
    def actual_fsync(fd):
        kind='directory' if stat.S_ISDIR(os.fstat(fd).st_mode) else 'file'
        original(fd);completed.append(kind)
    monkeypatch.setattr(os,'fsync',actual_fsync)
    def report(row):
        assert row['files_done']==completed.count('file')
        assert row['directories_done']==completed.count('directory')
        observed.append(deepcopy(row))
    result=render_spool.flush(tmp_path,progress=report)
    assert result['files']==2 and result['directories']==2
    assert completed==['file','file','directory','directory']
    assert observed[-1]['phase']=='completed'
    assert observed[-1]['last_completed_monotonic_ns'] is not None
    assert all((tmp_path/n).read_bytes()==raw for n,raw in before.items())


def test_failed_fsync_never_advances_its_completion_counter(tmp_path,monkeypatch):
    (tmp_path/'first').write_bytes(b'a');(tmp_path/'second').write_bytes(b'b')
    original=os.fsync;calls=[0];states=[]
    def fail_second(fd):
        calls[0]+=1
        if calls[0]==2:raise OSError('injected second-fsync failure')
        original(fd)
    monkeypatch.setattr(os,'fsync',fail_second)
    with pytest.raises(OSError,match='second-fsync'):
        render_spool.flush(tmp_path,progress=lambda row:states.append(deepcopy(row)))
    assert states[-1]['files_done']==1 and states[-1]['directories_done']==0
    assert not any(r['phase']=='completed' for r in states)


def test_channel_rejects_new_capture_after_sealing_configuration(tmp_path):
    from .test_render_channel import make_channel
    channel,data=make_channel(tmp_path)
    class Progress:
        def update(self,_):pass
        def fail(self,_):pass
    channel.configure_finalization(Progress())
    with pytest.raises(RuntimeError,match='capture after durable sealing'):
        channel.capture(data,0,2,0)
    channel.close()


def test_bounded_server_wait_claims_new_request_without_reissue(tmp_path):
    from .test_render_broker import make_store
    store,worker,job,path=make_store(tmp_path);(path/'request.json').unlink()
    def publish_later():time.sleep(.010);render_spool.publish(path/'request.json',job)
    sender=threading.Thread(target=publish_later);sender.start()
    actual=store.next_job(worker,wait_sec=.030);sender.join()
    assert actual['job']==job
    with pytest.raises(ValueError):store.next_job(worker,wait_sec=.030)
    store.close()


def test_empty_server_wait_is_bounded(tmp_path):
    from .test_render_broker import make_store
    store,worker,_,path=make_store(tmp_path);(path/'request.json').unlink();began=time.monotonic()
    assert store.next_job(worker,wait_sec=.030) is None
    assert time.monotonic()-began<.5
    with pytest.raises(ValueError):store.next_job(worker,wait_sec=.031)
    store.close()


def test_history_does_not_seal_a_result_when_final_flush_fails(tmp_path,monkeypatch):
    import json
    import sys
    from types import SimpleNamespace
    import numpy as np
    from . import render_history,live_telemetry
    from .evidence import reference
    source=tmp_path/'source.txt';source.write_text('explicit unit fixture')
    output=tmp_path/'output';output.mkdir();remote=tmp_path/'remote';remote.mkdir()
    (remote/'events.jsonl').write_text('{"roundtrip_sec":0.001}\n{"roundtrip_sec":0.002}\n')
    (tmp_path/'broker').mkdir();(tmp_path/'broker/worker_registration.json').write_text('{}')
    epoch=1794361000000000001
    captures=[dict(state=[t],cycle=0,sequence=i,stamp_ns=epoch+round(t*1e9),epoch_ns=epoch,
        original_frame_index=i,original_sensor=reference(source),original_depth=reference(source))
        for i,t in enumerate([.068,.136])]
    inputs=tmp_path/'inputs.json';inputs.write_text(json.dumps(dict(kind='unit_fixture',captures=captures,
        trace=reference(source),original_stream=reference(source))))
    mj=SimpleNamespace(MjData=lambda _:SimpleNamespace(),mj_getState=lambda _m,d,out,_spec:out.__setitem__(slice(None),d.state))
    context=dict(mj=mj,np=np,model=None,spec=1,manifest={'model_sha256':'a'*64})
    monkeypatch.setattr(render_history,'context',lambda _:context)
    monkeypatch.setattr(render_history,'restore_render_state',lambda _mj,_m,d,state,_spec:setattr(d,'state',state.copy()))
    class Camera:
        def __init__(self,*_args,**_kwargs):
            self.remote_renderer=SimpleNamespace(root=remote,scene_sha256='b'*64,durability=None)
            self.closed=False;self.check={'nominal_sensor_accepted':True,'p95_error_m':0.}
        def update(self,data,*_args,**_kwargs):self.packet=(None,{'stamp_ns':epoch+round(data.state[0]*1e9)})
        def metrics(self):return {}
        def close(self):
            if not self.closed:self.closed=True;raise OSError('injected final flush failure')
    monkeypatch.setattr(live_telemetry,'CameraTelemetry',Camera)
    monkeypatch.setenv('SIMULATION_VALIDATION_OUTPUT',str(output))
    monkeypatch.setattr(sys,'argv',['history','--inputs',str(inputs),'--render-session',str(tmp_path/'session.json')])
    with pytest.raises(OSError,match='final flush'):render_history.main()
    assert not (output/'history_results.json').exists()
