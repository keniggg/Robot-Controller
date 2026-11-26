"""Original C++ guard tests on constructed samples; Mock, not mj_step."""
import ctypes
import json
import math
import os
from pathlib import Path
from types import SimpleNamespace
import threading

import numpy as np
import pytest

from simulation_validation.inprocess_transport import InProcessTransport
from simulation_validation.virtual_feedback import VirtualFeedback


def encoder_parameters():
    return {
        '/alicia_d_driver_node/state_poll_rate_hz':10.,
        '/alicia_d_driver_node/feedback_max_velocity_rad_s':.3,
        '/alicia_d_driver_node/feedback_jump_base_tolerance_rad':.0123,
        '/alicia_d_driver_node/feedback_jump_confirm_samples':2,
        '/alicia_d_driver_node/reconnect_sync_tolerance_rad':.05,
        '/alicia_d_driver_node/actuation_command_probe_min_delta_rad':.02,
        '/alicia_d_driver_node/actuation_measured_response_min_delta_rad':.003,
        '/alicia_d_driver_node/actuation_confirmation_timeout_sec':1.,
        '/alicia_d_driver_node/actuation_confirmation_freshness_sec':2.,
        '/alicia_d_driver_node/gripper_stroke_m':.05,
    }


def test_sdk_encoder_measures_actual_positions_with_separate_true_speed(tmp_path):
    """Constructed Mock samples only; neither mj_step nor grasp evidence."""
    from sensor_msgs.msg import JointState
    params=encoder_parameters();bus=InProcessTransport(params,1_000_000_000).install()
    output=tmp_path/'mock_encoder';output.mkdir()
    driver=VirtualFeedback(bus,params,output,'mock-encoder-only','0'*64,measurement_model='sdk_encoder')
    driver.external_command_commit=True;samples=[];receipts=[]
    bus.subscriber('/alicia_d/accepted_joint_states',JointState,samples.append)
    bus.subscriber('/alicia_d/sdk_command',JointState,receipts.append)
    try:
        # The actual physical fingers need not be perfectly symmetric. SDK
        # reports the full gap; the command's symmetry guard must not be used.
        q=np.array([.123456,-.234567,.345678,-.456789,.567891,-.678912,-.019991,.020009])
        v=np.array([.09,-.08,.07,-.06,.05,-.04,.0003,.0007])
        original_q=q.copy();original_v=v.copy()
        measured,words=driver.quantize_measurement(q)
        assert int(words[-1])==800
        assert np.array_equal(q,original_q) and np.array_equal(v,original_v)
        with pytest.raises(ValueError):driver.quantize_command(q)
        # Sensor gap round-trips use the actual parser's arithmetic, which is
        # intentionally distinct from the command's word/1000*stroke target.
        for count in range(1001):
            gap=count/1000.*.05
            observed,encoded=driver.quantize_measurement([0.]*6+[-gap/2.,gap/2.])
            internal=(count/1000.)*100.*math.pi/180.
            expected=max(0.,min(100.,internal*180./math.pi))/100.*.05
            assert int(encoded[-1])==count and observed[-1]==expected
        with pytest.raises(ValueError):driver.quantize_measurement([0.]*6+[-.02501,.02501])

        raw=[]
        # Held command is deliberately different; it must not influence the
        # measured positions or create a command write/actuation receipt.
        held=[0.]*6+[-.01,.01]
        for index in range(1,6):
            source=q.copy();source[2]+=index*1e-15;raw.append(source.copy())
            stamp=1_000_000_000+index*100_000_000;bus.advance(stamp,run_timers=False)
            status=driver.observe(source,v,stamp,index,held);bus.drain()
            assert not status.startswith('CONFIRMED:')
        assert driver.acquired and samples and not receipts
        assert all(not sample.velocity for sample in samples)
        assert all(np.array_equal(sample.position,measured) for sample in samples)
        assert np.array_equal(q,original_q) and np.array_equal(v,original_v)
        stamp=samples[-1].header.stamp.to_nsec()
        physical_speed,step=driver.physical_velocity_sample(stamp,samples[-1].position)
        assert step==5 and np.array_equal(physical_speed,np.r_[v[:6],v[7]-v[6]])
        physical_speed[:]=999.
        assert driver.physical_velocity_sample(stamp,measured)[0][0]==v[0]
        with pytest.raises(ValueError,match='exact accepted encoder'):
            driver.physical_velocity_sample(stamp+1,measured)
        wrong=measured.copy();wrong[0]+=.001
        with pytest.raises(ValueError,match='exact accepted encoder'):
            driver.physical_velocity_sample(stamp,wrong)
        with pytest.raises(ValueError,match='new actual physics step'):
            driver.observe(q,v,stamp+100_000_000,5,held)
        with pytest.raises(ValueError,match='source clock reversal'):
            driver.observe(q,v,stamp,6,held)
        events=[json.loads(line) for line in (output/'virtual_feedback.jsonl').read_text().splitlines()]
        assert len(events)==5
        for index,event in enumerate(events):
            assert event['positions']==raw[index].tolist() and event['velocities']==v.tolist()
            assert event['public_positions']==measured.tolist() and event['public_velocities']==[]
            assert event['sdk_encoder_position_words']==words.tolist()
        config=json.loads((output/'virtual_feedback_contract.json').read_text())
        assert config['measurement_model']=='sdk_encoder'
        assert 'not published by this feedback adapter' in config['camera_tf_scope']
    finally:driver.close();bus.close()


def test_encoder_model_is_explicit_and_default_feedback_stays_continuous(tmp_path):
    """The default factor and invalid model rejection require no physics."""
    from sensor_msgs.msg import JointState
    params=encoder_parameters();bus=InProcessTransport(params,1_000_000_000).install()
    output=tmp_path/'mock_continuous';output.mkdir()
    with pytest.raises(ValueError,match='unsupported virtual joint measurement model'):
        VirtualFeedback(bus,params,output,'invalid','0'*64,measurement_model='rounded_scene')
    driver=VirtualFeedback(bus,params,output,'mock-default-only','0'*64)
    driver.external_command_commit=True;samples=[]
    bus.subscriber('/alicia_d/accepted_joint_states',JointState,samples.append)
    try:
        q=np.array([.123456]*6+[-.02251,.02251]);v=np.array([.001234]*6+[.0001,-.0002])
        for index in range(1,5):
            stamp=1_000_000_000+index*100_000_000;bus.advance(stamp,run_timers=False)
            driver.observe(q,v,stamp,index,q);bus.drain()
        assert driver.measurement_model=='continuous'
        assert np.array_equal(samples[-1].position,np.r_[q[:6],q[7]-q[6]])
        assert np.array_equal(samples[-1].velocity,np.r_[v[:6],v[7]-v[6]])
        with pytest.raises(ValueError):driver.physical_velocity_sample(stamp,samples[-1].position)
    finally:driver.close();bus.close()


def test_constant_hold_never_manufactures_actuation_confirmation():
    # Thresholds are the original header defaults in this isolated contract
    # unit test; actual experiments use their frozen configuration values.
    params={
        '/alicia_d_driver_node/state_poll_rate_hz':10.,
        '/alicia_d_driver_node/feedback_max_velocity_rad_s':.3,
        '/alicia_d_driver_node/feedback_jump_base_tolerance_rad':.0123,
        '/alicia_d_driver_node/feedback_jump_confirm_samples':2,
        '/alicia_d_driver_node/reconnect_sync_tolerance_rad':.05,
        '/alicia_d_driver_node/actuation_command_probe_min_delta_rad':.02,
        '/alicia_d_driver_node/actuation_measured_response_min_delta_rad':.003,
        '/alicia_d_driver_node/actuation_confirmation_timeout_sec':1.,
        '/alicia_d_driver_node/actuation_confirmation_freshness_sec':2.,
    }
    output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])/'mock_feedback';output.mkdir()
    bus=InProcessTransport(params,1_000_000_000).install()
    driver=VirtualFeedback(bus,params,output,'mock-contract-only','0'*64)
    from sensor_msgs.msg import JointState
    samples=[];references=[]
    bus.subscriber('/alicia_d/accepted_joint_states',JointState,samples.append)
    bus.subscriber('/alicia_d/control_reference',JointState,references.append)
    try:
        for i in range(1,20):
            ns=1_000_000_000+i*100_000_000;bus.advance(ns,run_timers=False)
            q=[0.]*6+[-.0225,.0225]
            status=driver.observe(q,[0.]*8,ns,i,q,command_stamp_ns=ns-2_000_000)
            bus.drain()
            assert not status.startswith('CONFIRMED:')
        assert driver.accepted==17 and driver.rejected==2
        assert status=='PENDING:COMMAND_SYNCHRONIZED'
        assert list(samples[-1].name)==['Joint%d'%i for i in range(1,7)]+['right_finger']
        assert samples[-1].position[-1]==.045
        assert references[-1].position[-1]==.045
        assert references[-1].header.stamp.to_nsec()==samples[-1].header.stamp.to_nsec()-2_000_000
        # Now provide a real contract command and a same-direction constructed
        # response. These fabricated inputs remain classified as Mock.
        q=(ctypes.c_double*6)(.03,0,0,0,0,0)
        assert driver.lib.virtual_contract_command(driver.handle,q,3.,1)==1
        q2=(ctypes.c_double*6)(.004,0,0,0,0,0)
        driver.lib.virtual_contract_feedback(driver.handle,q2,3.1)
        assert driver.lib.virtual_contract_status(driver.handle,3.1).decode().startswith('CONFIRMED:')
    finally:driver.close();bus.close()


def test_original_sdk_codec_precedes_write_and_receipt_requires_actual_decoded_values():
    """Mock write-boundary test; no mj_step or directional response is claimed."""
    from simulation_validation.virtual_execution import VirtualExecution
    from sensor_msgs.msg import JointState
    params={
        '/alicia_d_driver_node/state_poll_rate_hz':10.,
        '/alicia_d_driver_node/feedback_max_velocity_rad_s':.3,
        '/alicia_d_driver_node/feedback_jump_base_tolerance_rad':.0123,
        '/alicia_d_driver_node/feedback_jump_confirm_samples':2,
        '/alicia_d_driver_node/reconnect_sync_tolerance_rad':.05,
        '/alicia_d_driver_node/actuation_command_probe_min_delta_rad':.02,
        '/alicia_d_driver_node/actuation_measured_response_min_delta_rad':.003,
        '/alicia_d_driver_node/actuation_confirmation_timeout_sec':1.,
        '/alicia_d_driver_node/actuation_confirmation_freshness_sec':2.,
        '/alicia_d_driver_node/gripper_stroke_m':.05,
    }
    output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])/'mock_command_codec';output.mkdir()
    bus=InProcessTransport(params,1_000_000_000).install()
    driver=VirtualFeedback(bus,params,output,'mock-codec-contract-only','0'*64)
    driver.external_command_commit=True;receipts=[];references=[]
    bus.subscriber('/alicia_d/sdk_command',JointState,receipts.append)
    bus.subscriber('/alicia_d/control_reference',JointState,references.append)
    try:
        # Exhaustive original count round trips (including the documented FP
        # case encode(decode(count))). No code reproduces the codec formula to
        # make a runtime command; all commands use the compiled original header.
        for count in range(4096):
            request=[(count-2048)*(2*np.pi/4096)]*6+[-.0225,.0225]
            actual,words=driver.quantize_command(request)
            assert words[:6].tolist()==[count]*6
            again,roundtrip=driver.quantize_command(actual)
            assert np.array_equal(actual,again) and np.array_equal(words,roundtrip)
        for count in range(1001):
            gap=count/1000.*.05
            actual,words=driver.quantize_command([0.]*6+[-gap/2.,gap/2.])
            assert int(words[6])==count and actual[7]-actual[6]==gap
            assert 0.<=actual[7]-actual[6]<=.05
        high,words=driver.quantize_command([np.pi]*6+[-.025,.025])
        assert words.tolist()==[4095]*6+[1000] and high[7]-high[6]==.05
        for invalid in ([float('nan')]+[0.]*5+[-.01,.01],
                        [0.]*6+[-.02501,.02501]):
            with pytest.raises(ValueError):driver.quantize_command(invalid)
        assert not receipts  # Pure encoding is neither admission nor a write.

        held=np.array([0.]*6+[-.0225,.0225])
        # Constructed samples test only original acquisition/admission; this
        # fixture is explicitly Mock and never used by an experiment graph.
        for index in range(1,5):
            stamp=1_000_000_000+index*100_000_000;bus.advance(stamp,run_timers=False)
            driver.observe(held,np.zeros(8),stamp,index,held)
        bus.drain();assert driver.acquired and not receipts
        requested=np.array([.012345,-.009876,.006789,-.004321,.001234,0.,-.022513,.022513])
        stamp=bus.now_ns
        actual,words=driver.quantize_command(requested)
        assert not np.array_equal(requested,actual)
        assert int(words[-1])==901 and actual[-1]-actual[-2]==901./1000.*.05

        # Drive the real outer commit method with the value reported by a Mock
        # actuator writer. A writer that received raw targets cannot be given a
        # rounded receipt after the fact. No physical step is manufactured.
        execution=VirtualExecution.__new__(VirtualExecution)
        execution.bus=bus;execution.driver=driver;execution.epoch=1_000_000_000
        execution.lock=threading.RLock();execution.write_stamp=0;execution.last_transmit=-1
        execution.targets=held.copy();execution.requested_targets=held.copy();execution.written=held.copy()
        execution.last_observed_step=4;execution.pending=None
        execution.last_control_sample=-1;execution.command_period=20_000_000;execution.keepalive_period=100_000_000
        from simulation_validation.virtual_execution import point,ARM
        execution.desired=point(requested[:6]);execution.curve=None;execution.curve_start=0
        execution.gripper_curve=(None,.1);execution.gripper_start=1_300_000_000
        execution.gripper_goal=float(requested[7]-requested[6])
        execution.speed=dict.fromkeys(ARM,.3);execution.arm_limits=np.array([[-np.pi,np.pi]]*6)
        execution.command_velocity=np.zeros(8);environment=[]
        execution.reference=SimpleNamespace(map=lambda q:(np.asarray(q,float).copy(),2),
            environment=lambda *args:environment.append(args))
        produced=execution.next_command(.4,4)
        assert np.array_equal(produced,actual) and np.array_equal(execution.requested_targets,requested)
        assert not receipts and driver.last_committed_stamp is None
        with pytest.raises(ValueError,match='actual actuator write'):
            execution.commit_written(requested,.4,4)
        assert not receipts and driver.last_committed_stamp is None
        # Direct access to the lower receipt API is also unable to relabel a
        # raw command as decoded SDK evidence.
        with pytest.raises(ValueError,match='exact fresh original admission'):
            driver.commit_command(requested,stamp,5,motion=False)
        assert not receipts and driver.last_committed_stamp is None
        execution.commit_written(actual,.4,4);bus.drain()
        assert len(receipts)==1 and np.array_equal(receipts[0].position,actual[:6])
        assert references[-1].position[-1]==actual[7]-actual[6]
        assert np.array_equal(environment[-1][2],actual)
        assert np.array_equal(environment[-1][3],requested)
        assert driver.lib.virtual_contract_status(driver.handle,stamp/1e9).decode()=='PENDING:COMMAND_SYNCHRONIZED'
        with pytest.raises(ValueError):execution.commit_written(actual,.4,4)
        assert len(receipts)==1
    finally:driver.close();bus.close()
