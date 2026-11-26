"""Pipe contract tests; synthetic inputs are not grasp/physics evidence."""
import numpy as np
import pytest
from simulation_validation.graph_process import encode_packet, decode_packet
from simulation_validation.graph_process import GraphProcess


def packet():
    return (dict(color_bgr=np.arange(36, dtype=np.uint8).reshape(3,4,3)[:,::-1,:],
                 depth_raw=np.arange(12, dtype='>u2').reshape(3,4),
                 joint_positions=np.linspace(-1., 1., 6),
                 T_base_camera_link=np.eye(4), T_tool_camera_link=np.eye(4)),
            dict(schema=1, run_id='transport-test', sequence=0, stamp_ns=1793970213140278091,
                 simulation_time_sec=0., frame_id='camera_link',
                 camera=dict(width=4, height=3, fx=3., fy=3., cx=2., cy=1.5, depth_scale=.0001),
                 joint_names=['Joint%d'%i for i in range(1,7)],
                 time_source='constructed_transport_test_only'))


def test_public_sensor_bytes_and_integer_capture_time_are_exact():
    original, meta = packet()
    header, raw = encode_packet((original, meta))
    restored, received = decode_packet(header, raw)
    assert received == meta
    for name in original:
        assert restored[name].dtype == original[name].dtype
        assert np.array_equal(restored[name], original[name])
        assert not np.shares_memory(restored[name], original[name])


def test_private_truth_and_malformed_payload_rejected():
    arrays, meta = packet()
    with pytest.raises(ValueError, match='public'):
        encode_packet((dict(arrays, object_pose=np.eye(4)), meta))
    with pytest.raises(ValueError, match='metadata'):
        encode_packet((arrays, dict(meta, object_pose=[1,2,3])))
    header, raw = encode_packet((arrays, meta))
    with pytest.raises(ValueError):
        decode_packet(header, raw[:-1])
    with pytest.raises(ValueError):
        decode_packet(None, b'not-empty')
    header['arrays'][0]['dtype'] = 'O'
    with pytest.raises(ValueError):
        decode_packet(header, raw)
    arrays['T_tool_camera_link'][0,0] = np.nan
    with pytest.raises(ValueError):
        encode_packet((arrays, meta))


def test_observation_preflight_survives_process_snapshot_for_monitor():
    from simulation_validation.monitor_contract import observation_decision
    graph=GraphProcess.__new__(GraphProcess)
    graph.snapshot={'latest_observation_preflight':dict(source_stamp_ns=1793970213140278091,
        returned=False,geometry_ok=True,tabletop_candidate_count=32)}
    decision=observation_decision(graph.latest_observation_preflight,current=True)
    assert decision['state']=='direct_candidate_available'
    assert decision['source_stamp_ns']==1793970213140278091
    assert decision['reevaluated_in_current_run'] and not decision['motion_authorized']


def pipe_fixture(monkeypatch, response_at):
    import queue
    from types import SimpleNamespace
    from simulation_validation import graph_process as module
    now=[0.]
    graph=GraphProcess.__new__(GraphProcess)
    graph.counter=0;graph.costs={};graph.failure=None;graph.snapshot={}
    graph.writer=SimpleNamespace(send=lambda *a:None,failure=None)
    graph.process=SimpleNamespace(poll=lambda:None,returncode=None)
    class Responses:
        def get(self,timeout):
            now[0]+=timeout
            if now[0]<response_at:raise queue.Empty()
            return dict(index=1,operation=graph.test_operation,snapshot={'phase':'ready'})
    graph.responses=Responses()
    monkeypatch.setattr(module.time,'monotonic',lambda:now[0])
    return graph,now


def test_measured_slow_initialization_has_separate_bounded_wait(monkeypatch):
    from simulation_validation.graph_process import GRAPH_STARTUP_TIMEOUT_SEC
    graph,now=pipe_fixture(monkeypatch,61.)
    graph.test_operation='initialize'
    graph._call('initialize',timeout=GRAPH_STARTUP_TIMEOUT_SEC)
    assert graph.snapshot['phase']=='ready' and 61.<=now[0]<61.1


def test_normal_physics_handoff_keeps_original_three_second_timeout(monkeypatch):
    graph,now=pipe_fixture(monkeypatch,61.)
    graph.test_operation='update'
    with pytest.raises(TimeoutError,match='TASK_GRAPH_PIPE_TIMEOUT: update'):
        graph._call('update')
    assert 3.<=now[0]<3.1


def test_initialization_cannot_wait_without_bound(monkeypatch):
    from simulation_validation.graph_process import GRAPH_STARTUP_TIMEOUT_SEC
    graph,now=pipe_fixture(monkeypatch,1000.)
    graph.test_operation='initialize'
    with pytest.raises(TimeoutError,match='TASK_GRAPH_PIPE_TIMEOUT: initialize'):
        graph._call('initialize',timeout=GRAPH_STARTUP_TIMEOUT_SEC)
    assert GRAPH_STARTUP_TIMEOUT_SEC<=now[0]<GRAPH_STARTUP_TIMEOUT_SEC+.1


def test_timed_out_pipe_cannot_misattribute_late_reply_to_next_command(monkeypatch):
    graph,now=pipe_fixture(monkeypatch,61.)
    graph.test_operation='status'
    with pytest.raises(TimeoutError):graph._call('status')
    assert graph.failure=='TASK_GRAPH_PIPE_TIMEOUT: status'
    counter=graph.counter
    with pytest.raises(RuntimeError,match='TASK_GRAPH_PROCESS_FAILED'):
        graph._call('next_command')
    assert graph.counter==counter


def test_physical_finger_clearance_binds_same_step_without_changing_raw_joint_sample():
    """Constructed wire test; the physical owner supplies all three values."""
    graph=GraphProcess.__new__(GraphProcess)
    graph.last_sensor=None
    calls=[]
    graph._call=lambda *args:calls.append(args)
    q=[.1]*6+[-.02499612270455262,.025003880319869463]
    raw=q[:]
    graph.update(q,[0.]*8,29.702,14851,[-.1]*6+[-.025,.025],None,
                 command_sim_time=29.700,physical_aperture_m=.04999949702063608)
    operation,fields,payload=calls[0]
    assert operation=='update' and payload==b''
    assert fields['positions']==raw and q==raw
    assert fields['real_steps']==14851 and fields['sim_time']==29.702
    assert fields['physical_aperture_m']==.04999949702063608
    assert fields['command_sim_time']==29.700
