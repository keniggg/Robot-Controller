"""Constructed source/wall timing counterexamples, 0 MuJoCo steps.

The real gateway handler is AST-extracted without changing its body. Synthetic
lease replies and clocks exercise its original polling loop; two unrelated
contract helpers are identity fixtures. These are not physical/task proofs.
"""
import ast
from copy import deepcopy
import inspect
import math
import textwrap
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from simulation_validation import completion_source_poll as candidate

W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
SOURCE=W/'src/alicia_flexible_grasp_supervisor/scripts/motion_gateway_node.py'


class ObservationPathError(ValueError):
    pass


class FixtureClock:
    def __init__(self):
        self.source=10.;self.initial=10.;self.wall=100.;self.sleep_wall=.002
        self.epoch_ns=1_000_000_000;self.ros_offset_ns=0
        self.last_read_kind=None;self.external_ticks_remaining=0
        self.external_tick_pending=False;self.external_source_ticks=0
    def source_now(self):
        value=self.source
        # A fixture-owned external tick can occur after this read and before
        # the next ROS read. The candidate itself never advances source time.
        if self.external_ticks_remaining and self.last_read_kind=='ros':
            self.external_tick_pending=True
        self.last_read_kind='mono'
        return value
    def wall_now(self):return self.wall
    def ros_now(self):
        if self.external_tick_pending and self.external_ticks_remaining:
            self.source+=.002
            self.external_source_ticks+=1;self.external_ticks_remaining-=1
            self.external_tick_pending=False
        self.last_read_kind='ros'
        value=self.source if math.isfinite(self.source) else self.initial
        return self.epoch_ns+round((value-self.initial)*1e9)+self.ros_offset_ns
    def sleep(self,duration):
        assert duration==.002
        self.wall+=self.sleep_wall


class FixtureLease:
    ACTIVE_IDLE=2
    def __init__(self,clock,*,source_per_query=.00156,stationary_at=.45):
        self.timer=clock;self.clock=clock.source_now;self.ros_now_ns=clock.ros_now
        self.local_deadline=20.;self.outer_deadline=30.
        self.model=NS(epoch_ns=clock.epoch_ns,binding_id='fixture_binding',digest='fixture_digest')
        self.template=NS(owner_token='fixture_owner',goal_token='fixture_goal',epoch_ns=clock.epoch_ns,
                         binding_id='fixture_binding',deadline_ns=20_000_000_000,episode_deadline_ns=15_000_000_000)
        self.contract=NS(proof_sha256='fixture_proof')
        self.source_per_query=source_per_query;self.stationary_at=stationary_at
        self.queries=0;self.quiesces=0;self.quiesce_advance=0.;self.on_query=None
        self.reply_fault=None;self.replies=[];self.reply_snapshots=[]
    def query(self):
        self.queries+=1;self.timer.source+=self.source_per_query
        if self.on_query:self.on_query(self)
        stable=self.timer.source-self.timer.initial>=self.stationary_at
        values=dict(goal_terminal=True,goal_status=3,goal_error_code=0,pending_complete=stable,stationary=stable)
        if self.reply_fault:values.update(self.reply_fault)
        result=(NS(**values),NS(**values))
        self.replies.append(result);self.reply_snapshots.append([deepcopy(vars(s)) for s in result])
        return result
    def quiesce(self):
        self.quiesces+=1;self.timer.source+=self.quiesce_advance
        stamp=NS(to_nsec=lambda:self.timer.ros_now())
        values=dict(phase=2,output_gated=False,goal_terminal=True,goal_status=3,goal_error_code=0,
            pending_complete=True,stationary=True,header=NS(stamp=stamp),
            sdk_stamp_ns=self.timer.ros_now(),encoder_stamp_ns=self.timer.ros_now())
        return NS(**values),NS(**values)


@pytest.fixture
def fixture(monkeypatch):
    # Inspect uses the original filename/linenos: derive_source must authenticate
    # the real production body, rather than gain a fixture-hash bypass.
    tree=ast.parse(SOURCE.read_text())
    klass=next(x for x in tree.body if isinstance(x,ast.ClassDef)
               and any(isinstance(y,ast.FunctionDef) and y.name=='_record_completed_controller_reference' for y in x.body))
    fn=next(x for x in klass.body if isinstance(x,ast.FunctionDef)
            and x.name=='_record_completed_controller_reference')
    clock=FixtureClock();lease=FixtureLease(clock)
    ns=dict(__name__=__name__,ObservationPathError=ObservationPathError,
        GoalStatus=NS(SUCCEEDED=3),time=NS(sleep=clock.sleep),
        rospy=NS(is_shutdown=lambda:False,get_time=lambda:clock.ros_now()*1e-9),
        wire_digest=lambda plan:'fixture_wire_digest')
    exec(compile(ast.Module(body=[fn],type_ignores=[]),str(SOURCE),'exec'),ns)
    handler=ns['_record_completed_controller_reference']
    class Gateway:
        joint_names=['Joint'+str(i) for i in range(1,7)]+['right_finger']
        _record_completed_controller_reference=handler
        def _sdk_arm_words(self,values):
            assert len(values)==6 and all(math.isfinite(x) for x in values)
            return tuple(round(x*4096/(2*math.pi))+2048 for x in values)
    node=Gateway();node._physical_reference_lease=lease;node._control_reference_epoch_ns=clock.epoch_ns
    plan=NS(joint_trajectory=NS(joint_names=node.joint_names[:-1],points=[NS(positions=[0.]*6)]))
    from alicia_flexible_grasp.robot import physical_reference_contract as contract
    def validate(actual,*,wire_plan):
        assert actual is lease.contract and wire_plan is plan
    def physical(actual,model):
        assert actual is plan and model is lease.model
        return plan
    monkeypatch.setattr(contract,'validate_dual_reference',validate)
    monkeypatch.setattr(contract,'physical_plan_from_wire',physical)
    return NS(clock=clock,lease=lease,node=node,plan=plan,handler=handler,globals=ns)


def enable(f,tmp_path,**changes):
    options=dict(enabled=True,qualified_phase=True,virtual_execution=True,task_clock='physics',
                 real_wall_budget_sec=30.,wall_clock=f.clock.wall_now)
    options.update(changes)
    return candidate.install(f.node,tmp_path/'candidate',**options)


def run(f):
    return f.node._record_completed_controller_reference(f.plan)


def unchanged_replies(f):
    assert [[vars(s) for s in row] for row in f.lease.replies]==f.lease.reply_snapshots


def test_real_original_fixed251_exhausts_before_source_deadline(fixture):
    f=fixture
    with pytest.raises(ObservationPathError,match='PHYSICAL_COMPLETION_STATIONARY_TIMEOUT'):run(f)
    assert f.lease.queries==251 and f.lease.quiesces==0
    assert f.clock.source-f.clock.initial==pytest.approx(.39156)
    assert f.clock.source<f.clock.initial+.5
    unchanged_replies(f)


def test_candidate_waits_for_real_fixture_reply_inside_same_source_deadline(fixture,tmp_path):
    f=fixture;query=f.lease.query.__func__
    f.node.fixture_planner=NS(controller_reference_completion_callback=f.node._record_completed_controller_reference)
    restore=enable(f,tmp_path)
    try:
        assert f.node.fixture_planner.controller_reference_completion_callback is f.node._record_completed_controller_reference
        f.node.fixture_planner.controller_reference_completion_callback(f.plan)
        assert 251<f.lease.queries<321 and .45<=f.clock.source-f.clock.initial<.5
        assert f.lease.quiesces==1 and f.lease.query.__func__ is query
        proof=f.node._completed_command_reference
        assert proof['physical_reference']['release_verified'] is False
        assert proof['physical_reference']['proof_sha256']=='fixture_proof'
        unchanged_replies(f)
    finally:restore()
    assert f.node._record_completed_controller_reference.__func__ is f.handler
    assert f.node.fixture_planner.controller_reference_completion_callback.__func__ is f.handler



def test_real_external_tick_between_clock_and_ros_reads_is_not_a_mapping_failure(fixture,tmp_path):
    f=fixture;f.clock.external_ticks_remaining=1
    query=f.lease.query.__func__;restore=enable(f,tmp_path)
    try:
        run(f)
        assert f.clock.external_source_ticks==1
        assert f.clock.external_ticks_remaining==0
        assert .45<=f.clock.source-f.clock.initial<.5
        assert f.lease.quiesces==1 and f.lease.query.__func__ is query
        unchanged_replies(f)
    finally:restore()


def test_all_false_remains_rejected_at_original_source_deadline(fixture,tmp_path):
    f=fixture;f.lease.stationary_at=math.inf;restore=enable(f,tmp_path)
    try:
        with pytest.raises(ObservationPathError,match='PHYSICAL_COMPLETION_STATIONARY_TIMEOUT'):run(f)
        assert .5<=f.clock.source-f.clock.initial<.502
        assert f.lease.quiesces==0
        unchanged_replies(f)
    finally:restore()


def test_earlier_lease_deadline_is_not_extended(fixture,tmp_path):
    f=fixture;f.lease.local_deadline=f.clock.initial+.1;restore=enable(f,tmp_path)
    try:
        with pytest.raises(ObservationPathError,match='PHYSICAL_COMPLETION_STATIONARY_TIMEOUT'):run(f)
        assert .1<=f.clock.source-f.clock.initial<.102
        assert f.lease.quiesces==0
    finally:restore()


@pytest.mark.parametrize('source_per_query',[.5,.501,.6])
def test_fast_query_late_true_cannot_break_after_original_deadline(fixture,tmp_path,source_per_query):
    f=fixture;f.lease.source_per_query=source_per_query;f.lease.stationary_at=0.;restore=enable(f,tmp_path)
    try:
        with pytest.raises(ObservationPathError,match='PHYSICAL_COMPLETION_STATIONARY_TIMEOUT'):run(f)
        assert f.lease.queries==1 and f.lease.quiesces==0
        assert f.lease.replies[0][0].stationary is True  # Unchanged late reply, still rejected.
        unchanged_replies(f)
    finally:restore()


def test_quiesce_after_valid_break_keeps_its_original_scope(fixture,tmp_path):
    f=fixture;f.lease.quiesce_advance=.2;query=f.lease.query.__func__;restore=enable(f,tmp_path)
    try:
        run(f)
        assert f.clock.source-f.clock.initial>.5
        assert f.lease.quiesces==1 and f.lease.query.__func__ is query
        assert f.node._completed_command_reference['physical_reference']['quiescence_wait_sec']>.5
    finally:restore()


def test_frozen_source_stops_on_nonrenewed_real_wall_budget_without_source_progress(fixture,tmp_path):
    f=fixture;f.lease.source_per_query=0.;f.lease.stationary_at=math.inf;f.clock.sleep_wall=1.
    restore=enable(f,tmp_path)
    try:
        with pytest.raises(candidate.CompletionPollError,match='SIM_COMPLETION_SOURCE_STALLED'):run(f)
        assert f.clock.source==f.clock.initial
        assert f.clock.wall-100.==pytest.approx(30.)
        assert f.lease.quiesces==0 and f.lease.queries<=31
    finally:restore()


@pytest.mark.parametrize('fault',['nan','inf','backward','ros_backward','ros_divergence','owner','control_epoch','binding','owner_token','goal_token'])
def test_invalid_clock_or_changed_owner_cannot_gain_completion(fixture,tmp_path,fault):
    f=fixture;f.lease.stationary_at=0.
    def change(lease):
        if fault=='nan':f.clock.source=float('nan')
        elif fault=='inf':f.clock.source=math.inf
        elif fault=='backward':f.clock.source=f.clock.initial-.01
        elif fault=='ros_backward':f.clock.ros_offset_ns=-1_000_000_000
        elif fault=='ros_divergence':f.clock.ros_offset_ns=10_000_000
        elif fault=='owner':f.node._physical_reference_lease=NS()
        elif fault=='control_epoch':f.node._control_reference_epoch_ns+=1
        elif fault=='binding':lease.model.binding_id+='-changed'
        elif fault=='owner_token':lease.template.owner_token+='-changed'
        elif fault=='goal_token':lease.template.goal_token+='-changed'
    f.lease.on_query=change;restore=enable(f,tmp_path)
    try:
        with pytest.raises(candidate.CompletionPollError):run(f)
        assert f.lease.quiesces==0
        unchanged_replies(f)
    finally:restore()


@pytest.mark.parametrize('reply_fault',[dict(goal_terminal=False),dict(goal_status=4),dict(goal_error_code=1)])
def test_original_terminal_predicates_still_reject(fixture,tmp_path,reply_fault):
    f=fixture;f.lease.stationary_at=0.;f.lease.reply_fault=reply_fault;restore=enable(f,tmp_path)
    try:
        with pytest.raises(ObservationPathError,match='PHYSICAL_COMPLETION_TERMINAL_REQUIRED'):run(f)
        assert f.lease.quiesces==0
        unchanged_replies(f)
    finally:restore()


def test_disabled_is_original_method_no_output_or_additional_wait(fixture,tmp_path):
    f=fixture;output=tmp_path/'must_not_exist';restore=candidate.install(f.node,output,enabled=False)
    assert not output.exists() and f.node._record_completed_controller_reference.__func__ is f.handler
    with pytest.raises(ObservationPathError,match='PHYSICAL_COMPLETION_STATIONARY_TIMEOUT'):run(f)
    assert f.lease.queries==251 and f.lease.quiesces==0
    restore();assert not output.exists()


def test_derived_ast_has_only_the_exact_two_poll_changes(fixture):
    f=fixture;before,after,proof=candidate.derive_source(f.handler)
    assert ast.dump(ast.parse(before))==ast.dump(ast.parse(textwrap.dedent(inspect.getsource(f.handler))))
    old=ast.parse(before);new=ast.parse(after)
    old_loop=next(n for n in ast.walk(old) if isinstance(n,ast.For) and isinstance(n.iter,ast.Call) and isinstance(n.iter.func,ast.Name) and n.iter.func.id=='range' and len(n.iter.args)==1 and isinstance(n.iter.args[0],ast.Constant) and n.iter.args[0].value==251)
    loops=[n for n in ast.walk(new) if isinstance(n,ast.For) and isinstance(n.iter,ast.Call) and isinstance(n.iter.func,ast.Name) and n.iter.func.id=='_isolated_completion_polls']
    assert len(loops)==1;loop=loops[0];loop.iter=deepcopy(old_loop.iter)
    injected=[n for n in loop.body if isinstance(n,ast.Expr) and isinstance(n.value,ast.Call) and isinstance(n.value.func,ast.Name) and n.value.func.id=='_isolated_completion_check_deadline']
    assert len(injected)==1
    index=loop.body.index(injected[0]);assert index>0
    previous=loop.body[index-1]
    assert isinstance(previous,ast.Assign) and isinstance(previous.value,ast.Call) and isinstance(previous.value.func,ast.Attribute) and previous.value.func.attr=='query'
    loop.body.remove(injected[0])
    assert ast.dump(new)==ast.dump(old)
