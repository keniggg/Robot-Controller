"""Constructed R4 handoffs only; no pipes, processes, network, or physics starts."""
from copy import deepcopy
import json
import sys
from types import SimpleNamespace as NS

import numpy as np
import pytest

from . import sensor_process as sensor
from .graph_process import encode_packet, decode_packet
from .render_broker import discovery_session
from .render_channel import load_session
from .render_wire_v2 import capture_budget_sec
from .test_graph_process import packet


def session_file(tmp_path, functional=True):
    value = dict(schema=1, kind='isolated_windows_rgbd_render',
        session_id='render-'+'1'*32, purpose='complete_closure_task',
        cpu_fallback=False, physics_owner='Ubuntu', max_frames=3, lifetime_sec=1800,
        physics_output=str(tmp_path/'case'/'physics'), worker_files={'worker.py':'a'*64})
    if functional:
        value.update(task_clock_mode='physics', transport_policy=dict(schema=1,
            name='source_time_functional_4s_v1', warm_frame_wall_budget_sec=4.))
    path=tmp_path/'session.json';path.write_text(json.dumps(value))
    return path


def parent_fixture(tmp_path, monkeypatch, *, functional, age_sec, decode_sec=0.):
    parent=sensor.SensorProcess.__new__(sensor.SensorProcess)
    began=100_000_000_000;now=[began+round(age_sec*1e9)];sent=[]
    clock=NS(monotonic_ns=lambda:now[0],monotonic=lambda:now[0]/1e9)
    monkeypatch.setattr(sensor,'time',clock)
    parent.render_session=load_session(session_file(tmp_path,functional))
    parent.closed=False;parent.failure=None;parent.count=1;parent.in_rpc=False
    parent.latest=parent.packet=parent.last_metrics=None
    parent.capture_wall_total_sec=parent.capture_wall_max_sec=0.
    parent.warm_capture_over_2s=0;parent.warm_capture_overrun_records=[]
    parent.epoch_ns=1_794_361_000_000_000_001
    parent.process=NS(pid=123,stdout=NS(fileno=lambda:321))
    parent.c=dict(np=np,mj=NS(mj_getState=lambda model,data,out,spec:out.__setitem__(slice(None),data.state)),
        model=None,spec=8191,manifest=dict(state_size=3,run_id='mujoco-'+'2'*32,model_sha256='a'*64))
    data=NS(time=.068,state=np.array([.068,-0.,1.2345678901234567]))
    def send(request,raw,*,deadline):
        sent.append((deepcopy(request),raw,deadline))
        if clock.monotonic()>=deadline:raise TimeoutError('constructed send expired original deadline')
    parent.writer=NS(send=send)
    arrays,_=packet()
    def receive(fd,deadline):
        request,_,write_deadline=sent[-1]
        assert fd==321 and deadline==write_deadline
        ident=request['identity'];_,meta=packet()
        meta.update({key:ident[key] for key in ('stamp_ns','simulation_time_sec','sequence','run_id')})
        header,raw=encode_packet((arrays,meta))
        return dict(index=request['index'],wire_sequence=request['index'],
            identity=deepcopy(ident),latest=deepcopy(ident),error=None,packet=header,metrics={}),raw
    def decode(header,raw):
        value=decode_packet(header,raw)
        now[0]+=round(decode_sec*1e9)
        return value
    monkeypatch.setattr(sensor,'receive',receive)
    monkeypatch.setattr(sensor,'decode_packet',decode)
    return parent,data,began,sent,arrays


def test_explicit_four_seconds_includes_prior_delay_without_restamping(tmp_path,monkeypatch):
    parent,data,began,sent,arrays=parent_fixture(tmp_path,monkeypatch,functional=True,age_sec=2.5)
    before=data.state.tobytes()
    latest=parent.update(data,0,34,force=True,capture_monotonic_ns=began)
    request,raw,deadline=sent[0]
    assert request['capture_monotonic_ns']==began and deadline==104.
    assert raw==before==data.state.tobytes()
    assert latest['stamp_ns']==parent.epoch_ns+68_000_000
    assert parent.packet[1]['stamp_ns']==latest['stamp_ns']
    assert parent.packet[1]['simulation_time_sec']==.068
    for key,original in arrays.items():
        assert parent.packet[0][key].tobytes()==original.tobytes()
        assert parent.packet[0][key].dtype==original.dtype
    metrics=parent.metrics()['sensor_process']
    assert metrics['capture_wall_total_sec']==metrics['capture_wall_max_sec']==2.5
    assert metrics['warm_capture_over_original_2s']==1 and not metrics['real_time_accepted']
    record,=parent.warm_capture_overrun_records
    assert record['frame_index']==1 and record['stamp_ns']==latest['stamp_ns']
    assert record['capture_monotonic_ns']==began and record['capture_wall_sec']==2.5
    assert record['selected_budget_sec']==4. and record['accepted'] is True


@pytest.mark.parametrize('functional,age,decode,budget',[
    (False,2.5,0.,2.), (False,1.9,.2,2.), (True,3.9,.2,4.), (True,3.9,.1,4.)])
def test_original_deadline_rejects_late_send_or_decode_without_publication(
        tmp_path,monkeypatch,functional,age,decode,budget):
    parent,data,began,sent,_=parent_fixture(tmp_path,monkeypatch,
        functional=functional,age_sec=age,decode_sec=decode)
    before=data.state.tobytes()
    with pytest.raises(TimeoutError):parent.update(data,0,34,force=True,capture_monotonic_ns=began)
    assert sent[0][0]['capture_monotonic_ns']==began and sent[0][2]==100.+budget
    assert parent.packet is None and parent.latest is None and parent.count==1
    assert data.state.tobytes()==before and parent.failure and not parent.in_rpc
    if decode:
        record,=parent.warm_capture_overrun_records
        assert record['accepted'] is False and record['selected_budget_sec']==budget
        assert record['capture_monotonic_ns']==began
    else:assert parent.warm_capture_overrun_records==[]
    with pytest.raises(RuntimeError,match='no retry'):
        parent.update(data,0,35,force=True,capture_monotonic_ns=began)


@pytest.mark.parametrize('functional',[False,True])
def test_broker_discovery_exports_only_explicit_policy_and_preserves_budget(tmp_path,functional):
    session=load_session(session_file(tmp_path,functional));before=deepcopy(session)
    exposed=discovery_session(session)
    keys={'session_id','worker_files','max_frames','lifetime_sec'}
    assert set(exposed)==keys|({'purpose','task_clock_mode','transport_policy'} if functional else set())
    assert capture_budget_sec(exposed,0)==120. and capture_budget_sec(exposed,1)==(4. if functional else 2.)
    assert session==before and 'physics_output' not in exposed


@pytest.mark.parametrize('fault',['purpose','clock','policy','nonfinite','missing','null'])
def test_invalid_policy_cannot_cross_session_loader_or_discovery(tmp_path,fault):
    path=session_file(tmp_path);value=json.loads(path.read_text())
    if fault=='purpose':value['purpose']='historical_optical_qualification'
    elif fault=='clock':value['task_clock_mode']='wall'
    elif fault=='policy':value['transport_policy']['name']='unknown'
    elif fault=='nonfinite':value['transport_policy']['warm_frame_wall_budget_sec']=float('nan')
    elif fault=='missing':del value['transport_policy']['warm_frame_wall_budget_sec']
    elif fault=='null':value['transport_policy']=None
    path.write_text(json.dumps(value))
    with pytest.raises(ValueError):load_session(path)
    with pytest.raises(ValueError):discovery_session(value)


@pytest.mark.parametrize('module_name',['a_physics_run','a_physics_worker'])
@pytest.mark.parametrize('missing',[None,'clock','execution','qualification'])
def test_actual_entrypoint_requires_qualified_physics_scope_before_any_world_access(
        tmp_path,monkeypatch,module_name,missing):
    from importlib import import_module
    module=import_module('.'+module_name,__package__)
    path=session_file(tmp_path)
    argv=['entry','--static-scene','missing-scene','--static-zip','missing.zip',
        '--render-session',str(path),'--telemetry-rgbd','--closure-phase-study',
        '--production-graph-config','missing-graph']
    if module_name=='a_physics_run':
        argv+=['--output',str(tmp_path/'case'),'--source-manifest','missing-source',
            '--publication-root','missing-publication','--publication-pointer','missing-pointer']
    else:argv+=['--run-id','constructed']
    if missing!='clock':argv+=['--task-clock','physics']
    if missing!='execution':argv+=['--virtual-execution']
    if missing!='qualification':argv+=['--closure-phase-qualification','missing-qualification']
    monkeypatch.setattr(sys,'argv',argv)
    class StoppedBeforeWorldAccess(Exception):pass
    def stop(*_):raise StoppedBeforeWorldAccess()
    monkeypatch.setattr(module,'validate_run_budget',stop)
    if missing is None:
        with pytest.raises(StoppedBeforeWorldAccess):module.main()
    else:
        with pytest.raises(ValueError,match='physical-time|physical task clock'):module.main()
