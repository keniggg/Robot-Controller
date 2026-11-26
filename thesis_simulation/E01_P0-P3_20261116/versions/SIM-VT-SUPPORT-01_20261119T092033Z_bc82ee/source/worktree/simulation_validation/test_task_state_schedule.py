"""Constructed clock/transport checks; no robot, motion or physical success."""
import io
import json
import threading
import time

import pytest

from simulation_validation.async_transport import AsyncTransport
from simulation_validation.replay import original_module
from simulation_validation.task_state_schedule import TaskStateSchedule
from simulation_validation.transport import SimulationShutdown


def make_context(tmp_path, timeout=1.):
    from alicia_flexible_grasp_supervisor.msg import GraspState
    bus=AsyncTransport({},1_000_000_000,task_clock_binding=dict(
        source_epoch_ns=1_000_000_000,monotonic_origin_ns=1_000_000_000),
        task_clock_output=tmp_path/'clock').install()
    module=original_module('_simulation_original_schedule_task',
        'src/alicia_flexible_grasp_supervisor/scripts/grasp_task_node.py')
    task=module.GraspTaskNode.__new__(module.GraspTaskNode)
    task.active=True
    with bus.node('/mode_aware_grasp_task'):
        task.pub=bus.publisher('/grasp/state',GraspState)
    schedule=TaskStateSchedule(task,bus,tmp_path/'schedule',wall_timeout_sec=timeout)
    return bus,task,schedule


def start(call):
    done=threading.Event();errors=[]
    def target():
        try:call()
        except BaseException as exc:errors.append(exc)
        finally:done.set()
    thread=threading.Thread(target=target);thread.start()
    return thread,done,errors


def published(bus):
    from alicia_flexible_grasp_supervisor.msg import GraspState
    return [GraspState().deserialize(bytes.fromhex(x['bytes'])) for x in bus.publications]


def cleanup(bus,schedule,threads=()):
    bus.stop_requested=True
    with bus.clock_condition:bus.clock_condition.notify_all()
    for t in threads:t.join(1.)
    schedule.close();bus.close()


@pytest.mark.parametrize('stages',[(2,3),(7,0),(3,3),(6,7)])
def test_original_state_generation_waits_for_external_source_steps(tmp_path,stages):
    bus,task,schedule=make_context(tmp_path);thread,done,errors=start(
        lambda:[task.set_state(s,'same original content') for s in stages])
    try:
        assert not done.wait(.025) and bus.now_ns==1_000_000_000
        assert not bus.publications
        bus.advance(1_002_000_000)
        end=time.monotonic()+1
        while len(schedule.rows)<1 and time.monotonic()<end:time.sleep(.001)
        assert len(published(bus))==1 and not done.is_set()
        bus.advance(1_004_000_000);assert done.wait(1.) and not errors
        messages=published(bus)
        assert [m.stage for m in messages]==list(stages)
        assert [m.header.stamp.to_nsec() for m in messages]==[1_002_000_000,1_004_000_000]
        assert all(m.message=='same original content' for m in messages)
        assert bus.now_ns==1_004_000_000
    finally:cleanup(bus,schedule,[thread])


def test_stalled_source_does_not_invent_tick_or_publish(tmp_path):
    bus,task,schedule=make_context(tmp_path,.025)
    try:
        with pytest.raises(RuntimeError,match='PHYSICAL_SOURCE_STALLED'):task.set_state(3,'x')
        assert bus.now_ns==1_000_000_000 and not bus.publications
    finally:cleanup(bus,schedule)


def test_shutdown_interrupts_wait_without_publication(tmp_path):
    bus,task,schedule=make_context(tmp_path);thread,done,errors=start(lambda:task.set_state(3,'x'))
    try:
        assert not done.wait(.02)
        bus.stop_requested=True
        with bus.clock_condition:bus.clock_condition.notify_all()
        assert done.wait(.5) and isinstance(errors[0],SimulationShutdown)
        assert not bus.publications
    finally:cleanup(bus,schedule,[thread])


def test_original_special_budget_stamp_is_preserved(tmp_path):
    from types import SimpleNamespace
    bus,task,schedule=make_context(tmp_path)
    task._direct_contact_started_budget=SimpleNamespace(first_active_publication=True,start_stamp_ns=900_000_000)
    try:
        bus.advance(1_002_000_000);task.set_state(2,'original budget stamp')
        assert published(bus)[0].header.stamp.to_nsec()==900_000_000
        assert not task._direct_contact_started_budget.first_active_publication
    finally:cleanup(bus,schedule)


def test_source_step_during_original_call_is_also_respected(tmp_path):
    bus,task,schedule=make_context(tmp_path);original=schedule.original
    def delayed(*a,**kw):
        bus.advance(bus.now_ns+2_000_000)  # constructed external-source progress
        return original(*a,**kw)
    schedule.original=delayed
    try:
        bus.advance(1_002_000_000);task.set_state(2,'first')
        assert published(bus)[0].header.stamp.to_nsec()==1_004_000_000
        thread,done,errors=start(lambda:task.set_state(3,'second'))
        assert not done.wait(.025)
        bus.advance(1_006_000_000);assert done.wait(1.) and not errors
        assert [x.header.stamp.to_nsec() for x in published(bus)]==[1_004_000_000,1_008_000_000]
        thread.join()
    finally:cleanup(bus,schedule)


@pytest.mark.parametrize('kind',['duplicate','old','future','fresh','terminal'])
def test_original_gateway_order_and_revocation_checks_remain(tmp_path,kind):
    from alicia_flexible_grasp_supervisor.msg import GraspState
    from alicia_flexible_grasp.robot.observation_path_guard import CommittedObservationContexts
    bus,task,schedule=make_context(tmp_path)
    try:
        module=original_module('_simulation_original_schedule_gateway',
            'src/alicia_flexible_grasp_supervisor/scripts/motion_gateway_node.py')
        node=module.MotionGateway.__new__(module.MotionGateway)
        node._observation_context_lock=threading.RLock()
        node._observation_context_condition=threading.Condition(node._observation_context_lock)
        node._observation_contexts=CommittedObservationContexts()
        node._observation_task_state_stamp_ns=1_000_000_000
        node._pregrasp_task_stage=2;node._gui_direct_mode=False
        node._observation_contexts.set_active(True)
        bus.advance(1_004_000_000)
        stamp={'duplicate':1_000_000_000,'old':998_000_000,'future':1_006_000_000,
               'fresh':1_002_000_000,'terminal':1_002_000_000}[kind]
        msg=GraspState();msg.header.stamp=bus.rospy.Time(stamp//10**9,stamp%10**9)
        msg.stage=7 if kind=='terminal' else 3;msg.state='FAILED' if kind=='terminal' else 'MOVE_PREGRASP';msg.active=True
        raw=io.BytesIO();msg.serialize(raw);before=raw.getvalue()
        node._observation_task_state_cb(msg)
        raw=io.BytesIO();msg.serialize(raw);assert raw.getvalue()==before
        assert node._pregrasp_task_stage==({'fresh':3,'terminal':7}.get(kind,2))
        if kind in ('future','terminal'):assert not node._observation_contexts.active
    finally:cleanup(bus,schedule)


def test_concurrent_calls_serialize_without_retimestamps(tmp_path):
    bus,task,schedule=make_context(tmp_path);workers=[start(lambda s=s:task.set_state(s,'concurrent')) for s in (2,3)]
    try:
        for tick in (1_002_000_000,1_004_000_000):
            bus.advance(tick);time.sleep(.025)
        assert all(done.wait(1.) and not errors for _,done,errors in workers)
        assert sorted(m.stage for m in published(bus))==[2,3]
        assert [m.header.stamp.to_nsec() for m in published(bus)]==[1_002_000_000,1_004_000_000]
    finally:cleanup(bus,schedule,[t for t,_,_ in workers])


def test_requires_explicit_physical_clock_and_bounded_watchdog(tmp_path):
    from types import SimpleNamespace
    for timeout in (0.,-1.,11.):
        with pytest.raises(ValueError):TaskStateSchedule(None,SimpleNamespace(task_clock=True),tmp_path,wall_timeout_sec=timeout)
    with pytest.raises(ValueError):TaskStateSchedule(None,SimpleNamespace(task_clock=None),tmp_path)
