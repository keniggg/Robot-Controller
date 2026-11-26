"""Constructed transport tests, not CUDA qualification or physical grasp trials."""
import base64
import copy
import io
import json
from pathlib import Path
import threading
import time

import numpy as np
import pytest

from simulation_validation.gpu_wire import atom, dumps, identity, loads, sha, validate_payload
from simulation_validation.gpu_channel import CudaChannel
from simulation_validation.gpu_broker import Store


def fixture_payload():
    stream=io.BytesIO()
    np.savez_compressed(stream,color_bgr=np.zeros((3,4,3),dtype=np.uint8),depth_raw=np.ones((3,4),dtype=np.uint16))
    return dict(encoding='npz_base64',data_npz_b64=base64.b64encode(stream.getvalue()).decode(),
        request_id=7,snapshot_stamp_sec=1794022321.9845076,stamp_sec=1794022321.9845076,
        intrinsics=dict(width=4,height=3,fx=3.,fy=3.,cx=2.,cy=1.,depth_scale=.001),frame_id='virtual_camera',
        max_candidates=12,max_gripper_width_m=.05,candidate_width_tolerance_m=0.)


def fixture_session(tmp_path):
    experiments=tmp_path/'experiments';experiments.mkdir()
    session=dict(schema=1,kind='isolated_simulation_cuda_channel',session_id='gpu-'+'a'*32,
        experiment_root=str(experiments),cpu_fallback=False,hardware_connected=False,
        expected_runtime={'qualification':'constructed fixture only'},max_predictions=2)
    path=tmp_path/'session.json';atom(path,session)
    broker_dir=tmp_path/'broker';broker_dir.mkdir()
    broker=Store(path,broker_dir)
    report=dict(session_id=session['session_id'],runtime=session['expected_runtime'],network_all_cuda=True,
        cpu_fallback=False,network_syscalls_denied=['connect'],health=dict(ok=True,loaded=True,
        protocol_version=3,torch_cuda_available=True))
    return path,broker,report


def registered(tmp_path):
    session,broker,report=fixture_session(tmp_path);worker=broker.register(report)['worker_id']
    out=tmp_path/'experiments/case/physics';out.mkdir(parents=True)
    channel=CudaChannel(session,out,'mujoco-'+'b'*32,'c'*64)
    from simulation_validation.gpu_status_input import deliver
    deliver(session,out)
    return channel,broker,worker


def enqueue(channel,timeout=1):
    class Client:timeout_sec=timeout
    result={}
    def query():
        try:result['raw']=channel.request_bytes(Client(),'/predict',dumps(fixture_payload()))
        except Exception as exc:result['exception']=exc
    thread=threading.Thread(target=query);thread.start()
    for _ in range(100):
        if list(channel.spool.glob('*/request.json')):break
        time.sleep(.005)
    return thread,result


def reply_for(job,worker):
    response=dict(request_id=7,snapshot_stamp_sec=1794022321.9845076)
    raw=dumps(response)
    return dict(identity(job),worker_id=worker,response_b64=base64.b64encode(raw).decode(),response_sha256=sha(raw))


def test_request_bytes_and_original_time_survive_bidirectional_spool(tmp_path):
    channel,broker,worker=registered(tmp_path);thread,result=enqueue(channel)
    job=broker.next_job(worker)['job'];reply=reply_for(job,worker)
    assert base64.b64decode(job['request_b64'])==dumps(fixture_payload())
    assert broker.result(worker,reply)=={'accepted':True}
    thread.join(2);assert 'exception' not in result
    assert loads(result['raw'])['snapshot_stamp_sec']==fixture_payload()['snapshot_stamp_sec']
    with pytest.raises(ValueError,match='duplicate'):broker.result(worker,reply)
    channel.close()


@pytest.mark.parametrize('field,value',[
    ('run_id','mujoco-'+'f'*32),('model_sha256','d'*64),('request_sha256','e'*64),
    ('session_id','gpu-'+'f'*32),('worker_id','worker-foreign'),
])
def test_foreign_round_or_model_reply_is_never_published(tmp_path,field,value):
    channel,broker,worker=registered(tmp_path);thread,result=enqueue(channel)
    job=broker.next_job(worker)['job'];reply=reply_for(job,worker);reply[field]=value
    with pytest.raises(ValueError):broker.result(worker,reply)
    assert not list(channel.spool.glob('*/response.json'))
    channel.close();thread.join(2);assert 'exception' in result


def test_original_deadline_rejects_late_reply_and_keeps_evidence(tmp_path):
    channel,broker,worker=registered(tmp_path);thread,result=enqueue(channel,timeout=.08)
    job=broker.next_job(worker)['job'];thread.join(2)
    assert isinstance(result['exception'],TimeoutError)
    assert not broker.result(worker,reply_for(job,worker))['accepted']
    assert list(channel.spool.glob('*/received.json'))
    assert not list(channel.spool.glob('*/response.json'))
    channel.close()


def test_cancelled_request_is_not_reissued(tmp_path):
    channel,broker,worker=registered(tmp_path);thread,result=enqueue(channel)
    job=broker.next_job(worker)['job'];assert broker.next_job(worker) is None
    channel.close();thread.join(2)
    assert not broker.result(worker,reply_for(job,worker))['accepted']


@pytest.mark.parametrize('field,value',[
    ('cpu_fallback',True),('network_all_cuda',False),('runtime',{'wrong':'binary'}),
    ('network_syscalls_denied',[]),('health',{'ok':True,'loaded':False,'protocol_version':3}),
])
def test_unqualified_runtime_fails_registration(tmp_path,field,value):
    _,broker,report=fixture_session(tmp_path);report[field]=value
    with pytest.raises(ValueError):broker.register(report)


@pytest.mark.parametrize('mutation',['truth','width','timestamp','duplicate','nan','zip_extra'])
def test_unknown_truth_commands_changed_limits_and_malformed_payload_rejected(mutation):
    value=fixture_payload()
    if mutation=='truth':value['object_pose']=[1,2,3]
    elif mutation=='width':value['max_gripper_width_m']=.06
    elif mutation=='timestamp':value['stamp_sec']=0
    elif mutation=='zip_extra':
        stream=io.BytesIO();np.savez_compressed(stream,color_bgr=[0],depth_raw=[1],object_truth=[42])
        value['data_npz_b64']=base64.b64encode(stream.getvalue()).decode()
    raw=dumps(value)
    if mutation=='duplicate':raw=raw[:-1]+b',"request_id":8}'
    if mutation=='nan':raw=raw.replace(b'0.05',b'NaN')
    with pytest.raises(ValueError):validate_payload(raw)


def test_health_must_be_recent_actual_worker_registration(tmp_path):
    channel,broker,worker=registered(tmp_path)
    path=channel.session_path.parent/'broker/worker_status.json'
    status=loads(path.read_bytes());status['received_monotonic_ns']-=7_000_000_000;atom(path,status)
    from simulation_validation.gpu_status_input import deliver
    deliver(channel.session_path,channel.output)
    with pytest.raises(RuntimeError,match='NOT_FRESH'):channel.health()
    channel.close()


@pytest.mark.parametrize('field,value', [
    ('max_candidates', 301), ('max_candidates', True),
    ('max_gripper_width_m', -.001), ('max_gripper_width_m', .051),
    ('max_gripper_width_m', False), ('candidate_width_tolerance_m', .001),
    ('candidate_width_tolerance_m', False),
])
def test_invalid_prefilter_is_recorded_and_never_reaches_worker(tmp_path, field, value):
    channel, broker, worker = registered(tmp_path)
    payload = fixture_payload(); payload[field] = value
    raw = dumps(payload)
    with pytest.raises(ValueError):
        channel.request_bytes(type('Client', (), {'timeout_sec': 60.})(), '/predict', raw)
    assert broker.next_job(worker) is None
    assert not list(channel.spool.glob('*/request.json'))
    row = loads(Path(channel.events.name).read_bytes().splitlines()[-1])
    assert row['event'] == 'request_preflight_failed'
    assert row['request_published'] is False
    evidence = Path(row['original_request']['path'])
    assert evidence.read_bytes() == raw
    assert row['original_request']['sha256'] == sha(raw)
    channel.close()


def test_source_stamp_cannot_be_refreshed_by_worker(tmp_path):
    channel,broker,worker=registered(tmp_path);thread,result=enqueue(channel)
    job=broker.next_job(worker)['job'];reply=reply_for(job,worker)
    raw=dumps(dict(request_id=7,snapshot_stamp_sec=1794022322.9845076))
    reply.update(response_sha256=sha(raw),response_b64=base64.b64encode(raw).decode())
    with pytest.raises(ValueError,match='correlation changed'):broker.result(worker,reply)
    channel.close();thread.join(2)


def test_task_cannot_supply_an_arbitrary_spool_path(tmp_path):
    session,broker,report=fixture_session(tmp_path)
    other=tmp_path/'other';other.mkdir()
    with pytest.raises(ValueError,match='single isolated'):CudaChannel(session,other,'mujoco-'+'b'*32,'c'*64)


def test_original_client_still_checks_full_v3_response(tmp_path,monkeypatch):
    # The small synthetic empty candidate response tests transport only, not grasp inference.
    from alicia_flexible_grasp.vision import remote_grasp6d_client as original
    channel,broker,worker=registered(tmp_path)
    client=original.RemoteGrasp6DClient('http://127.0.0.1:1',timeout_sec=1.)
    client._request_bytes=lambda path,data:channel.request_bytes(client,path,data)
    out={}
    def consume():
        try:
            value=fixture_payload();intr=type('Intrinsics',(),value['intrinsics'])()
            out['result']=client.predict_bundle(np.zeros((3,4,3),dtype=np.uint8),np.ones((3,4),dtype=np.uint16),
                intr,request_id=7,snapshot_stamp_sec=value['snapshot_stamp_sec'],stamp_sec=value['stamp_sec'],
                max_gripper_width_m=.05)
        except Exception as exc:out['error']=exc
    thread=threading.Thread(target=consume);thread.start()
    for _ in range(100):
        pending=broker.next_job(worker)
        if pending:break
        time.sleep(.005)
    job=pending['job']
    response=dict(request_id=7,snapshot_stamp_sec=fixture_payload()['snapshot_stamp_sec'],ok=True,
        protocol_version=3,candidate_fields=list(original.GRASP6D_CANDIDATE_FIELDS),diagnostics={},candidates=[])
    response.update({key:0. for key in original.GRASP6D_PERFORMANCE_FIELDS})
    raw=dumps(response);reply=dict(identity(job),worker_id=worker,response_sha256=sha(raw),response_b64=base64.b64encode(raw).decode())
    broker.result(worker,reply);thread.join(2)
    assert 'error' not in out
    assert len(out['result'].candidates)==0
    assert out['result'].snapshot_stamp_sec==fixture_payload()['snapshot_stamp_sec']
    channel.close()
