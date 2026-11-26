import io
import json
import threading
from types import SimpleNamespace

import pytest

from simulation_validation.planning_diagnostics import PlanningDiagnostics


def recorder():
    d = PlanningDiagnostics.__new__(PlanningDiagnostics)
    d.bus = SimpleNamespace(now_ns=123)
    d.lock = threading.RLock()
    d.log = io.StringIO()
    d.sequence = 0
    d.samples = {}
    d.pending = {}
    d.closed = False
    d.instrumentation_wall_ns = 0
    d.observation_support_count = 0
    return d


def test_status_read_never_waits_for_audit_writer_lock():
    import time
    d=recorder();ready=threading.Event();release=threading.Event()
    first=d.progress()
    def held_writer():
        with d.lock:
            ready.set();release.wait(2.)
    thread=threading.Thread(target=held_writer);thread.start();assert ready.wait(1.)
    try:
        started=time.monotonic();cached=d.progress();elapsed=time.monotonic()-started
        assert elapsed<.2 and cached['diagnostics_busy']
        assert cached['snapshot_performance_ns']==first['snapshot_performance_ns']
        cached['completed']['injected']=1
    finally:release.set();thread.join()
    assert 'injected' not in d.progress()['completed']


def test_diagnostic_wrapper_preserves_argument_and_result_identity():
    d = recorder()
    token = object()
    def original(a, *, b):
        assert a is token and b is token
        return token
    assert d.wrap('fn', original)(token, b=token) is token
    assert d.pending == {}
    assert len(d.samples['fn']) == 1
    assert d.samples['fn'][0][0] >= 0


def test_diagnostic_wrapper_preserves_original_exception():
    d = recorder()
    error = RuntimeError('original rejection')
    def rejected():
        raise error
    with pytest.raises(RuntimeError) as caught:
        d.wrap('rejected', rejected)()
    assert caught.value is error
    assert d.pending == {}
    assert len(d.samples['rejected']) == 1


def test_gate_capture_preserves_geometry_result_and_arrays(tmp_path):
    import numpy as np
    d = recorder()
    d.output, d.gate_count = tmp_path, 0
    points = np.arange(600, dtype=np.float64).reshape(200, 3)
    result = {'ok': False, 'distance': -0.012, 'unavailable_metric': float('inf')}
    def gate(**kwargs):
        assert kwargs['target_points_base'] is points
        return result
    wrapped = d.capture_gate(gate)
    for _ in range(2): assert wrapped(target_points_base=points) is result
    paths = list(tmp_path.glob('gate_array_*.npy'))
    assert len(paths) == 1 and np.array_equal(np.load(paths[0]), points)
    saved = json.loads((tmp_path/'candidate_gate_0001.json').read_text())
    assert saved['result']['ok'] is False
    assert saved['result']['unavailable_metric'] == {'nonfinite':'inf'}
    assert saved['kwargs']['target_points_base']['shape'] == [200, 3]


def test_gate_capture_does_not_swallow_original_exception(tmp_path):
    d = recorder()
    d.output, d.gate_count = tmp_path, 0
    error = ValueError('bad original geometry')
    def gate(): raise error
    with pytest.raises(ValueError) as caught: d.capture_gate(gate)()
    assert caught.value is error and not list(tmp_path.iterdir())


def test_observation_support_preserves_identity_and_exact_failure(tmp_path):
    from dataclasses import dataclass
    @dataclass
    class Ticket:
        request_id: int
        snapshot_stamp_sec: float
    d=recorder();d.output=tmp_path
    prepared=SimpleNamespace(ticket=Ticket(7,123.125))
    candidate=object();target=object()
    result=({'reachable':False,'failure_code':'UNKNOWN_OBSERVATION_PATH_VIEW_INVALID'},
        {'view_qualification':{'minimum_image_edge_distance_px':6.745867672344616,
            'required_image_margin_px':24.,'unavailable':float('inf')}})
    def original(p,c,t):
        assert p is prepared and c is candidate and t is target
        return result
    assert d.capture_observation_support(original)(prepared,candidate,target) is result
    saved=json.loads((tmp_path/'observation_support_0001.json').read_text())
    assert saved['ticket']['snapshot_stamp_sec']==123.125
    assert saved['result'][0]==result[0]
    assert saved['result'][1]['view_qualification']['minimum_image_edge_distance_px']==6.745867672344616
    assert saved['result'][1]['view_qualification']['unavailable']=={'nonfinite':'inf'}
    assert not saved['verdict_modified'] and not saved['execution_authority']


def test_observation_support_bound_never_skips_original_call(tmp_path):
    d=recorder();d.output=tmp_path;d.observation_support_count=255
    called=[];prepared=SimpleNamespace(ticket={'request_id':9});result=({'reachable':True},{'ok':True})
    def original(*args):called.append(args);return result
    wrapped=d.capture_observation_support(original)
    for _ in range(3): assert wrapped(prepared,None,None) is result
    assert len(called)==3 and d.observation_support_count==258
    from simulation_validation.evidence import checked_path, reference
    assert sorted(p.name for p in tmp_path.iterdir()) == [
        'observation_support_0256.json', 'observation_support_0256_metrics.json']
    report = tmp_path/'observation_support_0256.json'
    metrics = json.loads((tmp_path/'observation_support_0256_metrics.json').read_bytes())
    assert metrics['record'] == reference(report)
    assert checked_path(metrics['record']) == report
    assert json.loads(report.read_bytes())['schema'] == 2
    assert metrics['codec'] == 'lossless_support_ticket_arrays_v1'
    assert metrics['blob_occurrences'] == 0


def test_observation_support_original_exception_remains_unmodified(tmp_path):
    d=recorder();d.output=tmp_path;error=RuntimeError('original cancellation')
    def original(*args):raise error
    with pytest.raises(RuntimeError) as caught:
        d.capture_observation_support(original)(None,None,None)
    assert caught.value is error and not list(tmp_path.iterdir())


@pytest.mark.parametrize('passed',[False,True])
def test_observation_ticket_retains_exact_original_ros_object_pose_bytes(tmp_path,passed):
    from dataclasses import dataclass
    from alicia_flexible_grasp_supervisor.msg import ObjectPose
    message=ObjectPose();message.header.stamp.secs=123;message.header.stamp.nsecs=17
    message.header.frame_id='base_link';message.label='unknown'
    raw=io.BytesIO();message.serialize(raw)
    @dataclass
    class Ticket:
        request_id: int
        context: object
    d=recorder();d.output=tmp_path
    result=({'reachable':passed},{'ok':passed,'reason':'original path verdict'})
    prepared=SimpleNamespace(ticket=Ticket(2,{'object':message}))
    assert d.capture_observation_support(lambda *args:result)(prepared,None,None) is result
    saved=json.loads((tmp_path/'observation_support_0001.json').read_text())
    encoded=saved['ticket']['context']['object']
    assert encoded['ros_message_type']==message._type
    assert bytes.fromhex(encoded['serialized_hex'])==raw.getvalue()
    decoded=ObjectPose().deserialize(bytes.fromhex(encoded['serialized_hex']))
    assert decoded.header.stamp.to_nsec()==123_000_000_017


@pytest.mark.parametrize('passed',[False,True])
def test_recording_error_cannot_replace_completed_original_verdict(tmp_path,monkeypatch,passed):
    import simulation_validation.planning_diagnostics as module
    d=recorder();d.output=tmp_path
    result=({'reachable':passed},{'ok':passed,'reason':'original verdict'})
    def broken(*args,**kwargs):raise OSError('diagnostic writer unavailable')
    monkeypatch.setattr(module,'write_new',broken)
    assert d.capture_observation_support(lambda *args:result)(SimpleNamespace(ticket={}),None,None) is result
    assert len(d.observation_support_record_errors)==1
    assert d.observation_support_record_errors[0]['diagnostic_recording_complete'] is False
