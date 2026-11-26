"""Constructed original ROS-message/scheduler contracts; zero mj_step calls.

Draft for adoption beside candidate runtime modules. Never executed by author.
"""
from contextlib import contextmanager
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace as NS, MethodType
import ast
import hashlib
import io
import json
import os
import threading
import traceback

import numpy as np
import pytest

from simulation_validation.async_transport import AsyncTransport
from simulation_validation.closure_endpoint_handoff import (
    ClosureEndpointHandoff, MESSAGE, RELEASE, STOP, expected_control_stop, validate_scope,
)
from simulation_validation.evidence import reference, write_new
from simulation_validation.replay import original_module
from simulation_validation.task_state_schedule import TaskStateSchedule
from simulation_validation.transport import UnavailableBoundary

EPOCH=1_000_000_000
STEP=2_000_000
TASK='/mode_aware_grasp_task'


def serialized(message):
    stream=io.BytesIO();message.serialize(stream);return stream.getvalue()


@contextmanager
def context(tmp_path,monkeypatch,*,begin=True,capture=True,endpoint_present=True):
    """No model/data/device: original task methods over actual local transport."""
    from alicia_flexible_grasp_supervisor.msg import Grasp6DPlan,GraspState
    from std_msgs.msg import String
    monkeypatch.setenv('INTEGRATED_SANDBOX','1')
    tmp_path.mkdir(parents=True,exist_ok=True)
    bus=AsyncTransport({},EPOCH,minimum_delivery_delay_ns=STEP,
        task_clock_binding=dict(source_epoch_ns=EPOCH,monotonic_origin_ns=EPOCH),
        task_clock_output=tmp_path/'clock').install()
    schedule=None;handoff=None;threads=[]
    try:
        module=original_module('_simulation_original_endpoint_task',
            'src/alicia_grasp_modes/scripts/mode_aware_grasp_task.py')
        task=module.ModeAwareGraspTaskNode.__new__(module.ModeAwareGraspTaskNode)
        selection=dict(mode='unknown',strategy='observe_return',generation=1,stamp_ns=EPOCH)
        plan=Grasp6DPlan();plan.plan_id='contact-plan-B';plan.valid=True
        plan.header.stamp=bus.rospy.Time(1,0);plan.header.frame_id='base_link'
        plan.diagnostic='CONTACT_EXECUTION_PLAN';plan.model_choice='unknown_tabletop'
        plan.target_track_id='constructed-track';plan.candidate_source='tabletop_geometry'
        plan.refinement_status='VALID_3D';plan.fused_view_count=2
        task.active=True;task.stage=10;task._task_event_lock=threading.RLock()
        task._task_event_run=dict(task_run_id='ab'*16,event_seq=7,selection=deepcopy(selection))
        task._mode_bound_selection=deepcopy(selection)
        task._bound_execution_plan=plan;task._bound_execution_plan_id=plan.plan_id
        task._direct_contact_started_budget=None
        finish_calls=[]
        def original_finish(owner,bound_plan,gcfg):
            finish_calls.append((owner,bound_plan,gcfg))
            return False  # explicit constructed callback; not a production/tactile result
        task._finish_grasp_without_lift=MethodType(original_finish,task)
        with bus.node(TASK):
            task.pub=bus.publisher('/grasp/state',GraspState)
            task._task_event_pub=bus.publisher('/grasp/task_event',String)
        schedule=TaskStateSchedule(task,bus,tmp_path/'schedule',wall_timeout_sec=.5)
        held=np.array([0.,0.,0.,0.,0.,0.,-.025,.025],dtype=np.float64)
        execution=NS(step_ns=STEP,command_period=20_000_000,active=None,pending=None,
            written=held.copy(),command_velocity=np.zeros(8),lock=threading.RLock())
        graph=NS(bus=bus,np=np,execution=execution,epoch=EPOCH,
            run_id='constructed-transport-no-physics',nodes={'task':task},
            twin_boundary=NS(closure_phase=True,available=True,evaluator=NS(phase_qualified=True)),
            closure_endpoint=None,original_start_plan_id='observation-plan-A',start_response=None,
            attempt=NS(finished=False,returncode=None,error=None,
                stop_reason=lambda:'ORIGINAL_ATTEMPT_RETURNED:6'))
        graph.phase=lambda: 'HOLDING' if task.stage==10 else 'COMPLIANT_CLOSE' if task.stage==4 else 'OTHER'
        handoff=ClosureEndpointHandoff(graph,tmp_path/'handoff');graph.endpoint_handoff=handoff
        plan_file=tmp_path/'plan.bin';plan_file.write_bytes(serialized(plan))
        endpoint=write_new(tmp_path/'endpoint.json',dict(kind='simulation_closure_endpoint_requested',
            plan_id=plan.plan_id,plan_wire=reference(plan_file),source_stamp_ns=EPOCH,
            original_production_success=False,hardware_connected=False,lift_tested=False))
        if capture:
            cfg={'constructed_input':True}
            assert task._finish_grasp_without_lift(plan,cfg) is False
            assert finish_calls==[(task,plan,cfg)]
        if endpoint_present:graph.closure_endpoint=endpoint
        if begin:handoff.begin(endpoint)
        ctx=NS(bus=bus,task=task,schedule=schedule,graph=graph,handoff=handoff,
            endpoint=endpoint,plan=plan,held=held,selection=selection,threads=threads,step=0,
            finish_calls=finish_calls,original_finish=task._finish_grasp_without_lift,
            physical_steps_executed=0)
        yield ctx
    finally:
        bus.stop_requested=True
        with bus.clock_condition:bus.clock_condition.notify_all()
        for thread in threads:thread.join(1.)
        if handoff is not None:handoff.restore_capture()
        if schedule is not None:schedule.close()
        bus.close()


def tick(c,step,*,drain=True):
    c.step=step;c.bus.advance(EPOCH+step*STEP)
    if drain:c.bus.drain()


def before(c):return c.handoff.before_next(c.step*.002,c.step)


def response(c,**changes):
    result=dict(plan_id='observation-plan-A',success=False,message=MESSAGE)
    result.update(changes);c.graph.start_response=result;return result


def start_original_final_states(c):
    """Actual original set_state/event hook; emulate original slot clear only."""
    first=threading.Event();done=threading.Event();errors=[]
    def call():
        try:
            with c.bus.node(TASK):
                c.task.set_state(10,MESSAGE,False)
                first.set()
                c.task.active=False
                c.task._bound_execution_plan=None;c.task._bound_execution_plan_id=None
                c.task.set_state(10,RELEASE,False)
        except BaseException as exc:errors.append(exc)
        finally:done.set()
    thread=threading.Thread(target=call);c.threads.append(thread);thread.start()
    return first,done,errors


def native_inactive_delivered(c):
    assert before(c) is True
    first,done,errors=start_original_final_states(c)
    assert not first.wait(.015) and c.bus.now_ns==EPOCH
    tick(c,1,drain=False);assert first.wait(.5)
    tick(c,2,drain=False);assert done.wait(.5) and not errors
    assert c.bus.now_ns==EPOCH+2*STEP
    c.bus.drain()  # only activeHOLDING has aged2ms; inactive is still queued
    assert c.handoff.ack is None
    tick(c,3)
    assert c.handoff.ack is not None and c.task.active is False
    assert c.physical_steps_executed==0


def complete(c):
    native_inactive_delivered(c)
    response(c)
    with pytest.raises(UnavailableBoundary,match='^'+STOP+'$'):before(c)
    assert c.handoff.stop is not None


def test_original_distinct_source_states_real_2ms_delivery_and_service_gate(tmp_path,monkeypatch):
    with context(tmp_path,monkeypatch) as c:
        native_inactive_delivered(c)
        assert c.graph.start_response is None
        assert before(c) is True and c.handoff.stop is None  # delivery alone is insufficient
        states=[x for x in c.schedule.rows for x in x['publications']]
        assert [x['active'] for x in states]==[True,False]
        assert [x['stamp_ns'] for x in states]==[EPOCH+STEP,EPOCH+2*STEP]
        assert c.handoff.ack['state']['delivered_source_ns']-c.handoff.ack['state']['source_stamp_ns']>=STEP
        assert c.handoff.ack['event']['payload']['bound_plan_id'] is None  # original finally cleared plan
        assert c.handoff.pending['plan_id']=='contact-plan-B'
        assert c.handoff.pending['original_start_plan_id']=='observation-plan-A'
        assert c.handoff.pending['plan_id']!=c.handoff.pending['original_start_plan_id']
        response(c)
        with pytest.raises(UnavailableBoundary,match='^'+STOP+'$'):before(c)
        record=json.loads(Path(c.handoff.stop['path']).read_bytes())
        assert record['extra_actual_steps']==3 and record['maximum_actual_steps']==10
        assert record['original_response']['success'] is False
        assert record['task_success_changed'] is False
        assert c.graph.execution.written.tobytes()==c.held.tobytes()


def test_response_arrives_before_inactive_delivery_cannot_stop_early(tmp_path,monkeypatch):
    with context(tmp_path,monkeypatch) as c:
        response(c)
        assert before(c) is True and c.handoff.ack is c.handoff.stop is None
        native_inactive_delivered(c)
        with pytest.raises(UnavailableBoundary,match='^'+STOP+'$'):before(c)


def valid_messages(c,**changes):
    from alicia_flexible_grasp_supervisor.msg import GraspState
    from std_msgs.msg import String
    payload=dict(kind='grasp_task_event_v1',schema_version=1,task_run_id='ab'*16,event_seq=8,
        stamp_ns=c.bus.now_ns,frame_id='',stage=10,state='HOLDING',active=False,success=False,
        message=RELEASE,selection=deepcopy(c.selection),authority='diagnostic_only',execution_authorized=False)
    payload.update(changes)
    state=GraspState();stamp=payload['stamp_ns'];state.header.stamp=c.bus.rospy.Time(stamp//10**9,stamp%10**9)
    for key in ('stage','state','active','success','message'):setattr(state,key,payload[key])
    return state,String(data=json.dumps(payload)),payload


def publish_messages(c,state,event,*,caller=TASK,only=None):
    from alicia_flexible_grasp_supervisor.msg import GraspState
    from std_msgs.msg import String
    with c.bus.node(caller):
        if only!='event':c.bus.publisher('/grasp/state',GraspState).publish(state)
        if only!='state':c.bus.publisher('/grasp/task_event',String).publish(event)


@pytest.mark.parametrize('mutation', [
    {'stamp_ns':EPOCH-STEP},{'stamp_ns':EPOCH+2*STEP},{'stage':7},
    {'state':'FAILED'},{'active':True},{'success':True},{'message':'other release'},
    {'task_run_id':'cd'*16},{'event_seq':7},{'event_seq':True},
    {'selection':dict(mode='unknown',strategy='observe_return',generation=2,stamp_ns=EPOCH)},
    {'kind':'another_task_event'},{'schema_version':2},
    {'authority':'execution_authority'},{'execution_authorized':True},
])
def test_rejected_current_run_source_stage_event_identity(tmp_path,monkeypatch,mutation):
    with context(tmp_path,monkeypatch) as c:
        assert before(c) is True;c.task.active=False
        state,event,_=valid_messages(c,**mutation)
        publish_messages(c,state,event);tick(c,1)
        assert c.handoff.ack is None and c.handoff.stop is None


@pytest.mark.parametrize('kind',['wrong_caller','state_only','event_only','no_delivery','task_still_active'])
def test_publication_alone_or_wrong_owner_is_not_terminal_ack(tmp_path,monkeypatch,kind):
    with context(tmp_path,monkeypatch) as c:
        before(c);c.task.active=(kind=='task_still_active')
        state,event,_=valid_messages(c)
        publish_messages(c,state,event,caller='/foreign' if kind=='wrong_caller' else TASK,
            only='state' if kind=='state_only' else 'event' if kind=='event_only' else None)
        if kind!='no_delivery':tick(c,1)
        else:c.bus.drain()  # original2ms delay has not elapsed
        assert c.handoff.ack is None


def test_mismatched_state_event_stamp_and_duplicate_ack_idempotence(tmp_path,monkeypatch):
    with context(tmp_path,monkeypatch) as c:
        before(c);c.task.active=False
        state,event,_=valid_messages(c);publish_messages(c,state,event,only='state');tick(c,1)
        _,event,_=valid_messages(c);publish_messages(c,state,event,only='event');tick(c,2)
        assert c.handoff.ack is None  # state stampEPOCH != event stampEPOCH+2ms
    with context(tmp_path/'duplicate',monkeypatch) as c:
        native_inactive_delivered(c)
        original=c.handoff.ack;ref=reference(c.handoff.output/'actual_inactive_delivery.json')
        state,event,_=valid_messages(c);publish_messages(c,state,event);tick(c,4)
        assert c.handoff.ack is original and reference(c.handoff.output/'actual_inactive_delivery.json')==ref
        assert c.handoff.stop is None and c.graph.start_response is None


@pytest.mark.parametrize('changes', [
    {'success':True},{'message':'TASK_STATE_PHYSICAL_SOURCE_STALLED'},
    {'plan_id':'unrelated'},{'plan_id':'contact-plan-B'},{'plan_id':None},
])
def test_wrong_original_service_response_not_authorized(tmp_path,monkeypatch,changes):
    with context(tmp_path,monkeypatch) as c:
        native_inactive_delivered(c)
        assert not c.handoff.allow_response(response(c,**changes))
        assert before(c) is True and c.handoff.stop is None


@pytest.mark.parametrize('acknowledged',[False,True])
def test_one_20ms_original_command_period_cap_even_without_service_response(tmp_path,monkeypatch,acknowledged):
    with context(tmp_path,monkeypatch) as c:
        if acknowledged:native_inactive_delivered(c)
        else:assert before(c) is True
        tick(c,9);assert before(c) is True
        tick(c,10)
        with pytest.raises(UnavailableBoundary,match='TERMINAL_HANDOFF_EXPIRED'):before(c)
        assert c.handoff.stop is None


@pytest.mark.parametrize('fault',['written','pending_target','pending_motion','new_action','velocity','stop','endpoint','source','step'])
def test_actual_held_eight_control_and_source_owner_guards(tmp_path,monkeypatch,fault):
    with context(tmp_path,monkeypatch) as c:
        before(c)
        if fault=='written':c.graph.execution.written[0]=np.nextafter(c.held[0],1.)
        elif fault=='pending_target':
            c.graph.execution.pending=dict(target=c.held.copy(),motion=False)
            c.graph.execution.pending['target'][6]+=1e-6
        elif fault=='pending_motion':c.graph.execution.pending=dict(target=c.held.copy(),motion=True)
        elif fault=='new_action':c.graph.execution.active=object()
        elif fault=='velocity':c.graph.execution.command_velocity[0]=1e-10
        elif fault=='stop':c.bus.stop_requested=True
        elif fault=='endpoint':c.graph.closure_endpoint=dict(c.endpoint,sha256='0'*64)
        elif fault=='source':c.graph.epoch+=1
        elif fault=='step':tick(c,1)
        else:raise AssertionError(fault)
        with pytest.raises(ValueError):
            c.handoff.before_next(c.step*.002,0 if fault=='step' else c.step)
        assert c.handoff.stop is None


@pytest.mark.parametrize('value',[np.zeros(7),np.zeros(9),np.full(8,np.nan),np.full(8,np.inf),np.zeros(8)])
def test_verify_command_rejects_malformed_or_changed_reference(tmp_path,monkeypatch,value):
    with context(tmp_path,monkeypatch) as c:
        c.graph.execution.pending=dict(target=c.held.copy(),motion=False)
        c.handoff.verify_command(c.held.copy())
        c.handoff.observe_update(0.,0,c.held.copy())
        with pytest.raises(ValueError):c.handoff.verify_command(value)
        with pytest.raises(ValueError):c.handoff.observe_update(0.,0,value)


def test_pending_and_duplicate_begin_keep_exact_invocation_and_control(tmp_path,monkeypatch):
    with context(tmp_path,monkeypatch) as c:
        pending=reference(c.handoff.output/'pending.json')
        c.handoff.begin(c.endpoint)
        assert reference(c.handoff.output/'pending.json')==pending
        c.plan.plan_id='foreign-new-plan'
        with pytest.raises(ValueError):c.handoff.capture(c.plan)
        with pytest.raises(ValueError):c.handoff.begin(dict(c.endpoint,sha256='0'*64))
        assert c.graph.execution.written.tobytes()==c.held.tobytes()


def test_finished_attempt_requires_original_phase_false_response(tmp_path,monkeypatch):
    with context(tmp_path,monkeypatch) as c:
        c.graph.attempt.finished=True;c.graph.attempt.returncode=6
        assert not c.handoff.allow_finished_attempt()
        response(c);assert c.handoff.allow_finished_attempt()
        c.graph.attempt.error={'message':'actual bug'};assert not c.handoff.allow_finished_attempt()
        c.graph.attempt.error=None;c.graph.attempt.returncode=0
        assert not c.handoff.allow_finished_attempt()  # never invent a production-success exit


def actual_exception_handler():
    tree=ast.parse(Path(__file__).with_name('graph_process.py').read_bytes())
    matches=[n for n in ast.walk(tree) if isinstance(n,ast.ExceptHandler)
        and any(isinstance(x,ast.ImportFrom) and x.module=='closure_endpoint_handoff'
            for x in n.body)]
    assert len(matches)==1,'actual source child classification changed: review extraction'
    return ast.fix_missing_locations(ast.Module(body=deepcopy(matches[0].body),type_ignores=[]))


def classify_actual_block(graph,operation,exception,*,prior=None,expected=None):
    env=dict(__name__='simulation_validation._constructed_endpoint_classifier',
        __package__='simulation_validation',graph=graph,operation=operation,
        row=dict(index=99,real_steps=3),failure=prior,expected_stop=expected,
        traceback=traceback)
    try:raise exception
    except BaseException as exc:
        env['exc']=exc;original=traceback.format_exc()
        exec(compile(actual_exception_handler(),'actual_graph_process_handler','exec'),env)
    assert env['error']['traceback']==original
    return env


def test_actual_child_classification_preserves_expected_stop_traceback(tmp_path,monkeypatch):
    with context(tmp_path,monkeypatch) as c:
        complete(c)
        assert expected_control_stop(c.graph,'next_command',UnavailableBoundary(STOP))
        actual=classify_actual_block(c.graph,'next_command',UnavailableBoundary(STOP))
        assert actual['failure'] is None
        assert actual['expected_stop']['error']['type']=='UnavailableBoundary'
        assert actual['expected_stop']['original_traceback_preserved'] is True
        assert actual['expected_stop']['task_success_changed'] is False


@pytest.mark.parametrize('fault',['default_off','no_proof','fake_proof','other_operation','other_exception','other_message','second_expected_stop'])
def test_actual_child_classification_other_errors_remain_fatal(tmp_path,monkeypatch,fault):
    with context(tmp_path,monkeypatch) as c:
        complete(c);operation='next_command';error=UnavailableBoundary(STOP);prior_expected=None
        if fault=='default_off':c.graph.endpoint_handoff=None
        elif fault=='no_proof':c.handoff.stop=None
        elif fault=='fake_proof':c.graph.endpoint_handoff=NS(expected_stop=lambda *a:True)
        elif fault=='other_operation':operation='update'
        elif fault=='other_exception':error=RuntimeError(STOP)
        elif fault=='other_message':error=UnavailableBoundary('actual different failure')
        elif fault=='second_expected_stop':prior_expected={'original':'already recorded'}
        result=classify_actual_block(c.graph,operation,error,expected=prior_expected)
        assert result['failure']['type']==type(error).__name__
        assert result['failure']['message']==str(error)
        assert result['expected_stop']==prior_expected


def test_actual_child_classification_never_clears_preceding_failure(tmp_path,monkeypatch):
    with context(tmp_path,monkeypatch) as c:
        complete(c);first={'type':'ValueError','message':'earlier actual failure'}
        result=classify_actual_block(c.graph,'next_command',UnavailableBoundary(STOP),prior=first)
        assert result['failure'] is first


@pytest.mark.parametrize('field,value',[('closure_endpoint_handshake_candidate','yes'),
    ('closure_phase_study',False),('virtual_execution',False),('qualify_stability',False),
    ('closure_phase_qualification',None),('production_graph_config',None),
    ('task_clock','wall'),('rounds',2),('rounds',True),('initial_checkpoint','x')])
def test_explicit_scope_and_default_off(tmp_path,field,value):
    assert validate_scope(NS()) is False
    args=NS(closure_endpoint_handshake_candidate=True,closure_phase_study=True,virtual_execution=True,
        qualify_stability=True,closure_phase_qualification='phase.json',production_graph_config='graph.json',
        task_clock='physics',rounds=1)
    setattr(args,field,value)
    with pytest.raises(ValueError):validate_scope(args)


def test_capture_wrapper_calls_original_once_preserves_false_and_restores_binding(tmp_path,monkeypatch):
    with context(tmp_path,monkeypatch) as c:
        # Original callback is an explicit spy, not a rewritten qualified adapter.
        assert len(c.finish_calls)==1 and c.finish_calls[0][0] is c.task
        assert c.handoff.captured['plan_id']=='contact-plan-B'
        assert c.handoff.captured['original_start_plan_id']=='observation-plan-A'
        original=c.handoff.original_finish
        c.handoff.restore_capture()
        assert c.task._finish_grasp_without_lift is original
        assert c.handoff.capture_wrapper is None


def test_missing_original_capture_cannot_adopt_an_endpoint(tmp_path,monkeypatch):
    with context(tmp_path,monkeypatch,begin=False,capture=False) as c:
        with pytest.raises(ValueError):before(c)
        assert c.handoff.pending is c.handoff.stop is None


def test_missing_original_endpoint_cannot_be_manufactured_by_helper(tmp_path,monkeypatch):
    with context(tmp_path,monkeypatch,begin=False,endpoint_present=False) as c:
        assert before(c) is False
        with pytest.raises(ValueError):c.handoff.begin(c.endpoint)
        assert c.graph.closure_endpoint is None and c.handoff.stop is None


def test_captured_invocation_survives_original_finally_clearing_bound_plan(tmp_path,monkeypatch):
    with context(tmp_path,monkeypatch,begin=False) as c:
        c.task._bound_execution_plan=None;c.task._bound_execution_plan_id=None
        c.task._task_event_run=None
        assert before(c) is True
        assert c.handoff.pending['plan_id']=='contact-plan-B'
        assert c.handoff.pending['original_start_plan_id']=='observation-plan-A'
        assert c.handoff.pending['task_run_id']=='ab'*16


def test_real_inactive_delivery_before_lazy_begin_is_cached_not_fabricated(tmp_path,monkeypatch):
    with context(tmp_path,monkeypatch,begin=False) as c:
        c.task.active=False
        state,event,_=valid_messages(c)
        publish_messages(c,state,event);tick(c,1)
        assert c.handoff.pending is c.handoff.ack is None
        assert len(c.handoff.history)==2
        assert before(c) is True  # adopts original endpoint then authentic cached deliveries
        assert c.handoff.ack is not None and c.graph.start_response is None
        assert c.handoff.first['real_steps']==1
        assert c.handoff.pending['request_source_ns']==EPOCH
        assert c.handoff.ack['acknowledged_source_ns']==EPOCH+STEP
        response(c)
        with pytest.raises(UnavailableBoundary,match='^'+STOP+'$'):before(c)
        assert c.physical_steps_executed==0
