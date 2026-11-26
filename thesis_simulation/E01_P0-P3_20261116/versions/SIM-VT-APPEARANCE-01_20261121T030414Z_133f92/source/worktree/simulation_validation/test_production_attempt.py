"""Constructed transport peers; actual source runner, no physical/task success."""
import json
import time

import pytest

from simulation_validation.async_transport import AsyncTransport
from simulation_validation.production_attempt import ProductionAttempt, RunnerRosTransport, OWNER, wire_reference


@pytest.fixture
def bus():
    selected=dict(mode='unknown', strategy='observe_return', generation=1, stamp_ns=1_000_000_000)
    value=AsyncTransport({'/grasp_mode/selection':selected, '/grasp_6d/plan_validity_sec':5.},
                         2_000_000_000).install()
    try:
        yield value
    finally:
        value.close()


def register_peers(bus, request_success):
    from alicia_flexible_grasp_supervisor.srv import TriggerZero, TriggerZeroResponse, StartGrasp, StartGraspResponse
    bus.rospy.Service('/grasp_6d/request_plan',TriggerZero,
        lambda req:TriggerZeroResponse(request_success, 'constructed request refusal' if not request_success else 'constructed request receipt'))
    for name in ('/grasp_6d/replan_execution','/grasp/current_plan'):
        bus.rospy.Service(name,TriggerZero,lambda req:TriggerZeroResponse(False,'no execution authority'))
    bus.rospy.Service('/grasp/start',StartGrasp,lambda req:StartGraspResponse(False,'must not be invoked'))


def await_finished(attempt):
    deadline=time.monotonic()+3.
    while not attempt.finished and time.monotonic()<deadline:
        time.sleep(.01)
    assert attempt.finished


def test_original_runner_stops_on_request_refusal_without_promoting_or_starting(bus,tmp_path):
    register_peers(bus,False)
    starts=[];responses=[]
    attempt=ProductionAttempt(bus,tmp_path/'attempt',starts.append,responses.append)
    try:
        attempt.start();await_finished(attempt)
        assert attempt.error is None and attempt.returncode==2
        assert [x['service'] for x in bus.calls]==['/grasp_6d/request_plan']
        assert bus.calls[0]['callerid']==OWNER
        assert not starts and not responses
        rows=[json.loads(x) for x in (attempt.output/'events.jsonl').read_text().splitlines()]
        assert rows[-1]['kind']=='service_response'
        assert rows[-1]['response']['bytes_hex'].startswith('00')
        with pytest.raises(RuntimeError,match='single use'):attempt.start()
    finally:
        attempt.close()


def test_missing_registry_dependency_is_original_failure_and_not_network_fallback(bus,tmp_path):
    attempt=ProductionAttempt(bus,tmp_path/'attempt',lambda x:None,lambda x:None)
    try:
        attempt.start();await_finished(attempt)
        assert attempt.returncode is None
        assert 'no implemented process-local service' in attempt.error['message']
        assert not bus.calls
    finally:
        attempt.close()


def test_waiting_original_runner_obeys_experiment_stop_and_does_not_start(bus,tmp_path):
    register_peers(bus,True)
    starts=[]
    attempt=ProductionAttempt(bus,tmp_path/'attempt',starts.append,lambda x:None)
    try:
        attempt.start()
        deadline=time.monotonic()+2.
        while not bus.calls and time.monotonic()<deadline:time.sleep(.01)
        assert bus.calls and not attempt.finished
        bus.stop_requested=True
        attempt.close();await_finished(attempt)
        assert not starts
        assert all(x['service']=='/grasp_6d/request_plan' for x in bus.calls)
        result=json.loads((attempt.output/'results.json').read_text())
        assert result['experiment_stopped'] and not result['full_task_acceptance_inferred']
        assert result['preview_wait']['outcome']=='experiment_stopped'
        assert result['preview_wait']['requested_timeout_sec']==300.
    finally:
        attempt.close()


@pytest.mark.parametrize('elapsed,terminal,changed,stopped,has_preview,expected',[
    (1.5,'',False,False,False,'preview_wait_timeout'),
    (.1,'',False,False,False,'unclassified_early_return'),
    (2.,'COLLISION',False,False,False,'original_terminal'),
    (2.,'',True,False,False,'selection_changed'),
    (2.,'',False,True,False,'experiment_stopped'),
    (2.,'',False,False,True,'preview_received'),
])
def test_wait_observer_preserves_original_call_result_clock_and_cause(
        monkeypatch,elapsed,terminal,changed,stopped,has_preview,expected):
    from types import SimpleNamespace
    import simulation_validation.production_attempt as module
    ticks=iter([10_000_000_000,10_000_000_000+round(elapsed*1e9)])
    monkeypatch.setattr(module,'time',SimpleNamespace(monotonic_ns=lambda:next(ticks)))
    runner=SimpleNamespace(terminal_reason=terminal,selection_changed=changed)
    transport=SimpleNamespace(now_ns=2_000_000_137,stop_requested=stopped)
    preview=object() if has_preview else None
    calls=[];records=[]
    def original(timeout):
        calls.append(timeout)
        return preview
    observed=module.observed_preview_wait(original,runner,transport,records.append)
    assert observed(1.5) is preview
    assert calls==[1.5] and len(records)==1
    record=records[0]
    assert record['outcome']==expected and record['elapsed_wall_sec']==elapsed
    assert record['requested_timeout_sec']==1.5
    assert record['source_before_ns']==record['source_after_ns']==2_000_000_137
    assert record['deadline_or_inputs_modified'] is False
    assert vars(runner)==dict(terminal_reason=terminal,selection_changed=changed)


def test_wait_observer_preserves_original_exception(monkeypatch):
    from types import SimpleNamespace
    import simulation_validation.production_attempt as module
    ticks=iter([0,1])
    monkeypatch.setattr(module,'time',SimpleNamespace(monotonic_ns=lambda:next(ticks)))
    error=RuntimeError('original wait failure');records=[]
    def original(timeout):raise error
    wait=module.observed_preview_wait(original,SimpleNamespace(),
        SimpleNamespace(now_ns=123,stop_requested=False),records.append)
    with pytest.raises(RuntimeError) as caught:wait(300.)
    assert caught.value is error
    assert records[0]['outcome']=='original_wait_raised'
    assert records[0]['original_exception_type']=='RuntimeError'


@pytest.mark.parametrize('code,error,wait_outcome,terminal,expected',[
    (3,None,'preview_wait_timeout','','ORIGINAL_PREVIEW_WAIT_TIMEOUT'),
    (3,None,'original_terminal','COLLISION','ORIGINAL_PLANNING_RETURNED_WITHOUT_EXECUTABLE_PLAN:COLLISION'),
    (3,None,'experiment_stopped','','ORIGINAL_ATTEMPT_RETURNED:3'),
    (3,None,'unclassified_early_return','','ORIGINAL_ATTEMPT_RETURNED:3'),
    (3,None,None,'','ORIGINAL_ATTEMPT_RETURNED:3'),
    (2,None,'preview_wait_timeout','','ORIGINAL_ATTEMPT_RETURNED:2'),
    (3,{'message':'transport failed'},'preview_wait_timeout','','ORIGINAL_ATTEMPT_RETURNED:transport failed'),
])
def test_exit_classification_requires_observed_wait_or_original_terminal(
        code,error,wait_outcome,terminal,expected):
    attempt=ProductionAttempt.__new__(ProductionAttempt)
    attempt.returncode=code;attempt.error=error;attempt.terminal_reason=terminal
    attempt.preview_wait=dict(outcome=wait_outcome) if wait_outcome else None
    assert attempt.stop_reason()==expected


def test_service_observation_preserves_real_refusal_and_exact_plan_id(bus):
    from alicia_flexible_grasp_supervisor.srv import StartGrasp,StartGraspResponse
    observed=[];received=[]
    bus.rospy.Service('/grasp/start',StartGrasp,lambda req:(received.append(req)
        or StartGraspResponse(False,'original peer rejected current plan')))
    proxy=RunnerRosTransport(bus,observed.append)
    with bus.node(OWNER):
        proxy.init_node('mode_aware_grasp_runner',anonymous=True)
        result=proxy.ServiceProxy('/grasp/start',StartGrasp)(True,'exact-plan-id')
    assert not result.success and result.message=='original peer rejected current plan'
    assert received[0].plan_id=='exact-plan-id'
    assert received[0]._connection_header['callerid']==OWNER
    assert observed[-1]['success'] is False and observed[-1]['plan_id']=='exact-plan-id'
    with pytest.raises(ValueError,match='initialization'):
        proxy.init_node('some_other_node',anonymous=True)


def test_preview_observation_keeps_future_stamp_and_original_rejection(bus,tmp_path):
    from alicia_flexible_grasp_supervisor.msg import Grasp6DPlan
    from alicia_grasp_modes.selection import parse_selection
    attempt=ProductionAttempt(bus,tmp_path/'attempt',lambda x:None,lambda x:None)
    runner=attempt.module.ModeAwareGraspRunner()
    runner.selection=parse_selection(bus.rospy.get_param('/grasp_mode/selection'))
    runner.minimum_stamp_ns=bus.now_ns
    runner.plan_validity_sec=bus.rospy.get_param('/grasp_6d/plan_validity_sec')
    observed=[];proxy=RunnerRosTransport(bus,observed.append)
    proxy.Subscriber('/grasp_6d/preview_plan_enriched',Grasp6DPlan,runner.on_preview)
    publisher=bus.publisher('/grasp_6d/preview_plan_enriched',Grasp6DPlan)
    message=Grasp6DPlan();message.valid=False
    message.candidate_source='near_field_terminal';message.diagnostic='constructed terminal refusal'
    message.header.stamp=bus.rospy.Time(2,137)
    try:
        publisher.publish(message);bus.drain()
        assert runner.terminal_reason==''
        assert observed[-1]['header_stamp_ns']==2_000_000_137
        assert observed[-1]['source_stamp_ns']==2_000_000_000
        assert observed[-1]['message']==wire_reference(message)
        # A second genuinely received message at a later source time may be
        # accepted; the observer never refreshes or edits either message.
        bus.advance(2_002_000_000)
        publisher.publish(message);bus.drain()
        assert runner.terminal_reason=='constructed terminal refusal'
        assert observed[-1]['terminal_after']==runner.terminal_reason
        assert observed[-1]['callback_inputs_modified'] is False
    finally:
        attempt.close()
