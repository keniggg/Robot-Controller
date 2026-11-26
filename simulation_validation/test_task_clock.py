"""Constructed time/transport tests, never physical success or motion evidence."""
import importlib
import inspect
import json
import os
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace as NS

import pytest

from .async_transport import AsyncTransport
from .task_clock import cpp_reference_clock_header


def bus_for(output):
    return AsyncTransport({},10_000_000_000,
        task_clock_binding=dict(source_epoch_ns=10_000_000_000,monotonic_origin_ns=20_000_000_000),
        task_clock_output=output).install()


def test_bound_defaults_module_globals_and_later_imports_share_actual_source_time(tmp_path):
    from alicia_flexible_grasp.robot import contracted_trajectory as existing
    before=existing.ContractedTrajectoryExecutor.__init__.__kwdefaults__['clock']
    host=(time.time,time.monotonic,time.perf_counter,time.sleep)
    name='alicia_flexible_grasp.robot.lift_path_continuity'
    assert name not in sys.modules, 'late import fixture must start unloaded'
    bus=bus_for(tmp_path/'clock')
    try:
        now=bus.task_clock.monotonic
        assert existing.time.monotonic==now
        assert existing.ContractedTrajectoryExecutor(None,None).clock==now
        late=importlib.import_module(name)
        assert late.time is bus.task_clock.proxy
        assert inspect.signature(late.validate_lift_trajectory).parameters['clock'].default==now
        assert now()==20.
        time.sleep(.03);assert now()==20. and bus.now_ns==10_000_000_000
        bus.advance(10_012_000_000)
        assert now()==pytest.approx(20.012,abs=1e-12)
        assert existing.time.time_ns()==10_012_000_000
        assert host==(time.time,time.monotonic,time.perf_counter,time.sleep)
        with pytest.raises(ValueError):bus.advance(10_011_999_999)
    finally:bus.close()
    assert existing.ContractedTrajectoryExecutor.__init__.__kwdefaults__['clock'] is before
    assert inspect.signature(late.validate_lift_trajectory).parameters['clock'].default is time.monotonic
    assert host==(time.time,time.monotonic,time.perf_counter,time.sleep)


def test_real_wait_cannot_expire_physical_action_but_simulated_expiry_still_cancels_and_holds(tmp_path):
    from alicia_flexible_grasp.robot.contracted_trajectory import ContractedTrajectoryExecutor
    bus=bus_for(tmp_path/'clock');entered=threading.Event();events=[];result=[]
    class Client:
        def send_goal(self,goal):events.append('send');entered.set()
        def wait_for_result(self,timeout):time.sleep(.005);return False
        def cancel_goal(self):events.append('cancel')
    class Hold:
        def get_num_connections(self):return 1
        def publish(self,message):events.append('hold')
    goal=NS(trajectory=NS(points=[NS(time_from_start=NS(to_sec=lambda:.01))]),
            goal_time_tolerance=NS(to_sec=lambda:0.))
    executor=ContractedTrajectoryExecutor(Client(),Hold())
    worker=threading.Thread(target=lambda:result.append(executor.execute(goal,
        before_send=lambda:None,still_authorized=lambda:True)))
    try:
        worker.start();assert entered.wait(.5)
        time.sleep(2.08)  # Original numeric 0.01 + 0 + 2 second limit has elapsed on the host.
        assert worker.is_alive() and events==['send'] and not result
        bus.advance(12_020_000_000);worker.join(.5)
        assert not worker.is_alive() and result==[(False,'observation action deadline exceeded; controller hold requested')]
        assert events==['send','cancel','hold']
    finally:
        if worker.is_alive():bus.advance(30_000_000_000);worker.join(1.)
        bus.close()


def test_real_pipe_watchdog_still_expires_while_task_time_is_frozen(tmp_path):
    from .direct_graph_pipe import receive
    bus=bus_for(tmp_path/'clock');read,write=os.pipe();os.set_blocking(read,False)
    try:
        began=time.monotonic()
        with pytest.raises(TimeoutError):receive(read,began+.04)
        assert .035<=time.monotonic()-began<.5
        assert bus.task_clock.monotonic()==20. and bus.now_ns==10_000_000_000
    finally:os.close(read);os.close(write);bus.close()


@pytest.mark.parametrize('bad',[None,{}, {'source_epoch_ns':True,'monotonic_origin_ns':1},
    {'source_epoch_ns':1,'monotonic_origin_ns':0}])
def test_invalid_or_unpaired_clock_binding_rejects(tmp_path,bad):
    from .task_clock import TaskClock
    if bad is None:
        with pytest.raises(ValueError):AsyncTransport({},1,task_clock_output=tmp_path/'clock')
    else:
        with pytest.raises(ValueError):TaskClock(lambda:1,bad,tmp_path/'clock')


def test_source_header_edit_is_only_the_clock_read_and_unexpected_source_rejects(tmp_path):
    from .isolation import WORKSPACE
    original=WORKSPACE/'src/real-arm/alicia_d_driver/include/alicia_d_driver/physical_reference_ros.hpp'
    before=original.read_bytes();root=cpp_reference_clock_header(original,tmp_path/'good')
    changed=(root/'alicia_d_driver/physical_reference_ros.hpp').read_bytes()
    assert original.read_bytes()==before and changed!=before
    assert changed.replace(b'isolated_reference_transport::task_monotonic()',
        b'std::chrono::duration<double>(\n            std::chrono::steady_clock::now().time_since_epoch()).count()')==before
    invalid=tmp_path/'invalid.hpp';invalid.write_bytes(before.replace(b'std::chrono::steady_clock',b'other_clock'))
    with pytest.raises(ValueError):cpp_reference_clock_header(invalid,tmp_path/'bad')


def test_original_cpp_dual_endpoint_uses_same_clock_and_still_rejects_missing_evidence(tmp_path):
    from alicia_d_driver.srv import SetPhysicalReference,SetPhysicalReferenceRequest
    from .virtual_execution_reference import PhysicalReferenceEndpoints
    bus=bus_for(tmp_path/'clock')
    endpoints=PhysicalReferenceEndpoints(bus,{'/alicia_controller/stop_trajectory_duration':.5},tmp_path/'endpoints')
    try:
        start=endpoints.clock_sample();assert start==pytest.approx(20.,abs=1e-12)
        time.sleep(.03);assert endpoints.clock_sample()==start
        bus.advance(10_002_000_000)
        assert endpoints.clock_sample()==pytest.approx(bus.task_clock.monotonic(),abs=1e-12)
        for name in ('/alicia_d/physical_reference','/bessica_d_hw_interface/physical_reference'):
            with bus.node('/motion_gateway'):
                request=SetPhysicalReferenceRequest();request.operation=request.PREPARE
                rejected=bus.rospy.ServiceProxy(name,SetPhysicalReference)(request)
            expected=('REFERENCE_SOURCE_SAMPLE_NOT_RETAINED' if name.startswith('/alicia_d/')
                      else 'REFERENCE_DRIVER_NOT_PREPARED')
            assert not rejected.success and rejected.code==expected
            assert not rejected.state.evidence_valid
            with bus.node('/untrusted_clock_test'):
                request=SetPhysicalReferenceRequest();request.operation=request.PREPARE
                rejected=bus.rospy.ServiceProxy(name,SetPhysicalReference)(request)
            assert not rejected.success and rejected.code=='REFERENCE_MUTATION_CALLER_REJECTED'
    finally:endpoints.close();bus.close()


def test_actual_perception_child_shares_origin_and_never_advances_time_by_waiting(tmp_path):
    from .perception_process import PerceptionProcess
    from .evidence import checked_path
    record=json.loads(os.environ['SIMULATION_CLOCK_PARAMETERS'])
    parameters=json.loads(checked_path(record).read_bytes())['parameters']
    epoch=1_794_407_527_643_577_084
    binding=dict(source_epoch_ns=epoch,monotonic_origin_ns=20_000_000_000)
    bus=AsyncTransport(parameters,epoch,task_clock_binding=binding,
                       task_clock_output=tmp_path/'parent_clock').install()
    child=None
    try:
        child=PerceptionProcess(bus,tmp_path/'perception')
        cfg=json.loads((tmp_path/'perception/configuration.json').read_bytes())
        assert cfg['task_clock_binding']==binding
        time.sleep(.03);assert bus.now_ns==epoch
        bus.advance(epoch+12_000_000);child.advance()
        child.close()
        result=json.loads((tmp_path/'perception/child_results.json').read_bytes())
        clock=json.loads((tmp_path/'perception/task_clock/results.json').read_bytes())
        assert not result['failure'] and not result['background_failures']
        assert result['last_source_ns']==epoch+12_000_000 and result['physical_steps']==0
        assert clock['binding']==binding and clock['simulated_elapsed_sec']==.012
        assert clock['real_elapsed_sec']>.03 and not clock['global_host_clock_replaced']
    finally:
        if child is not None:child.close()
        bus.close()
