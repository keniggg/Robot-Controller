"""Default-off simulation derivative of the original completion polling clock.

Two exact source edits only. Original terminal/stationary predicates, query,
real sleep, numerical deadlines and post-loop quiescence remain unchanged.
"""
import ast
import difflib
from functools import wraps
import hashlib
import inspect
import json
import math
import os
from pathlib import Path
import textwrap
import threading
import time
from types import MethodType, SimpleNamespace

from .evidence import reference, write_new
from .frozen_collision_replay import bound_output

POLICY='isolated_completion_original_source_deadline_v1'
EXPECTED_HANDLER_SHA256='46885b9e223e51eeaeae9a7e08142cdc43f907dcc6040e7a7112c24f106ea652'
_REAL_MONOTONIC=time.monotonic
_ACTIVE=threading.local()
ITER='for _ in range(251):'
ITER_NEW='for _ in _isolated_completion_polls(self, lease, started, deadline):'
QUERY='            states = lease.query()\n'
CHECK='            _isolated_completion_check_deadline(self, lease, started, deadline)\n'


class CompletionPollError(RuntimeError):
    pass


def validate_scope(enabled, *, qualified_phase, virtual_execution, task_clock):
    if type(enabled) is not bool or (enabled and not (
            qualified_phase is True and virtual_execution is True and task_clock=='physics')):
        raise ValueError('completion source polling requires qualified isolated physics time')


def derive_source(original):
    before=textwrap.dedent(inspect.getsource(original))
    if hashlib.sha256(before.encode()).hexdigest()!=EXPECTED_HANDLER_SHA256:
        raise ValueError('original completed-reference callback differs from reviewed source')
    if before.count(ITER)!=1 or before.count(QUERY)!=1 or CHECK in before:
        raise ValueError('original completion polling anchors differ')
    after=before.replace(ITER,ITER_NEW).replace(QUERY,QUERY+CHECK)
    if after.replace(ITER_NEW,ITER).replace(CHECK,'')!=before:
        raise ValueError('undeclared completion source change')
    tree=ast.parse(after);loops=[n for n in ast.walk(tree) if isinstance(n,ast.For)
        and isinstance(n.iter,ast.Call) and isinstance(n.iter.func,ast.Name)
        and n.iter.func.id=='_isolated_completion_polls']
    if len(loops)!=1:raise ValueError('exactly one original polling loop required')
    loop=loops[0];expected=ast.parse('_isolated_completion_check_deadline(self, lease, started, deadline)').body[0]
    if (len(loop.body)<2 or ast.dump(loop.body[1],include_attributes=False)!=ast.dump(expected,include_attributes=False)
            or ast.dump(loop.body[0],include_attributes=False)!=ast.dump(ast.parse('states = lease.query()').body[0],include_attributes=False)):
        raise ValueError('deadline guard must immediately follow original query')
    loop.iter=ast.parse('range(251)',mode='eval').body;del loop.body[1]
    normalized=ast.dump(tree,include_attributes=False)
    if normalized!=ast.dump(ast.parse(before),include_attributes=False):
        raise ValueError('two-edit rollback does not recover the original AST')
    return before,after,dict(ast_edits=2,all_other_ast_unchanged=True,
        original_numeric_deadlines_unchanged=True,query_and_states_unchanged=True,
        real_sleep_unchanged=True,post_loop_quiesce_unchanged=True,
        original_ast_sha256=hashlib.sha256(normalized.encode()).hexdigest())


def _finite(value):
    return type(value) in (int,float) and math.isfinite(value)


class _Scope:
    def __init__(self,call,lease,started,deadline):
        self.call=call;self.node=call.node;self.lease=lease;self.started=started;self.deadline=deadline
        self.local=lease.local_deadline;self.outer=lease.outer_deadline
        if (not all(_finite(x) for x in (started,deadline,self.local,self.outer))
                or deadline!=min(self.local,started+.5) or deadline<started):
            raise CompletionPollError('SIM_COMPLETION_ORIGINAL_DEADLINE_CHANGED')
        self.identity=(lease.model.epoch_ns,lease.model.binding_id,
            lease.template.owner_token,lease.template.goal_token)
        if (type(self.identity[0]) is not int or self.identity[0]<=0
                or any(type(x) is not str or not x for x in self.identity[1:])):
            raise CompletionPollError('SIM_COMPLETION_OWNER_INVALID')
        self.first=None;self.last=None;self.first_ns=None;self.last_ns=None
        self.mapping_origin_ns=None;self.mapping_origin_clock=None
        self.offset_low=None;self.offset_high=None;self.brackets=[]
        self.polls=0;self.post_query_checks=0
        self.check()

    def check(self):
        lease=self.lease
        if (self.node._physical_reference_lease is not lease
                or self.call.lease is not lease
                or self.node._control_reference_epoch_ns!=self.identity[0]
                or (lease.model.epoch_ns,lease.model.binding_id,
                    lease.template.owner_token,lease.template.goal_token)!=self.identity
                or lease.local_deadline!=self.local or lease.outer_deadline!=self.outer):
            raise CompletionPollError('SIM_COMPLETION_OWNER_CHANGED')
        wall=self.call.adapter.wall_clock()
        if not _finite(wall) or wall<self.call.wall_started:
            raise CompletionPollError('SIM_COMPLETION_REAL_CLOCK_INVALID')
        if wall-self.call.wall_started>=self.call.adapter.budget:
            raise CompletionPollError('SIM_COMPLETION_SOURCE_STALLED')
        before=lease.ros_now_ns();now=lease.clock();after=lease.ros_now_ns()
        if (not _finite(now) or type(before) is not int or type(after) is not int
                or before<self.identity[0] or after<before or now<self.started
                or (self.last is not None and (now<self.last or before<self.last_ns))):
            raise CompletionPollError('SIM_COMPLETION_SOURCE_CLOCK_INVALID')
        if self.first is None:
            self.first=now;self.first_ns=before
            self.mapping_origin_ns=before;self.mapping_origin_clock=now
        # Translate the absolute offset interval by one frozen origin before
        # converting nanoseconds to float. This is algebraically the bracket
        # [mono-after_ns*1e-9, mono-before_ns*1e-9] without large-epoch cancellation.
        low=(now-self.mapping_origin_clock)-(after-self.mapping_origin_ns)/1e9
        high=(now-self.mapping_origin_clock)-(before-self.mapping_origin_ns)/1e9
        feasible_low=low if self.offset_low is None else max(self.offset_low,low)
        feasible_high=high if self.offset_high is None else min(self.offset_high,high)
        bracket=dict(ros_before_ns=before,monotonic=now,ros_after_ns=after,
            offset_low_sec=low,offset_high_sec=high,
            intersection_low_sec=feasible_low,intersection_high_sec=feasible_high)
        self.brackets.append(bracket)
        if feasible_low>feasible_high+1e-6:
            raise CompletionPollError('SIM_COMPLETION_SOURCE_CLOCK_MAPPING_CHANGED')
        self.offset_low=feasible_low;self.offset_high=feasible_high
        self.last=now;self.last_ns=after
        return now

    def report(self):
        return dict(original_started=self.started,original_deadline=self.deadline,
            original_local_deadline=self.local,original_outer_deadline=self.outer,
            first_source_clock=self.first,last_source_clock=self.last,
            first_source_ns=self.first_ns,last_source_ns=self.last_ns,
            source_clock_brackets=self.brackets,mapping_tolerance_sec=1e-6,
            mapping_origin_ns=self.mapping_origin_ns,mapping_origin_clock=self.mapping_origin_clock,
            offset_intersection_low_sec=self.offset_low,offset_intersection_high_sec=self.offset_high,
            polls=self.polls,post_query_checks=self.post_query_checks,
            source_elapsed_sec=None if self.last is None else self.last-self.started,
            original_numeric_half_second_limit=.5,original_deadlines_retained=True,
            state_values_changed=False,source_time_advanced_by_candidate=False,
            lease_query_replaced=False,post_loop_quiesce_changed=False)


def _scope(node,lease,started,deadline):
    call=getattr(_ACTIVE,'call',None)
    if call is None or call.node is not node or call.lease is not lease:
        raise CompletionPollError('SIM_COMPLETION_CALLBACK_SCOPE_REQUIRED')
    if call.scope is None:call.scope=_Scope(call,lease,started,deadline)
    elif (call.scope.lease is not lease or call.scope.started!=started or call.scope.deadline!=deadline):
        raise CompletionPollError('SIM_COMPLETION_SCOPE_CHANGED')
    return call.scope


def _isolated_completion_polls(node,lease,started,deadline):
    scope=_scope(node,lease,started,deadline);index=0
    while scope.check()<deadline:
        scope.polls+=1
        yield index
        index+=1


def _isolated_completion_check_deadline(node,lease,started,deadline):
    scope=_scope(node,lease,started,deadline);scope.post_query_checks+=1
    if scope.check()>=deadline:
        raise scope.call.adapter.original_error('PHYSICAL_COMPLETION_STATIONARY_TIMEOUT')


def _planner_routes(node,callback):
    rows=[]
    for name,value in list(vars(node).items()):
        try:observed=vars(value).get('controller_reference_completion_callback')
        except TypeError:continue
        if observed==callback:rows.append((name,value))
    return rows


def install(node,output,*,enabled=False,qualified_phase=False,virtual_execution=False,
            task_clock='wall',real_wall_budget_sec=30.,wall_clock=None):
    validate_scope(enabled,qualified_phase=qualified_phase,virtual_execution=virtual_execution,task_clock=task_clock)
    if not enabled:return lambda:None
    if type(real_wall_budget_sec) not in (int,float) or real_wall_budget_sec!=30.:
        raise ValueError('reuse exact finite30s graph resource budget')
    root=bound_output();output=Path(output).absolute()
    if output.resolve()!=output or root not in output.parents:
        raise ValueError('completion candidate output must bind the isolated experiment')
    original=node._record_completed_controller_reference
    function=getattr(original,'__func__',None)
    if function is None or getattr(original,'__self__',None) is not node:
        raise ValueError('instance-bound original callback required')
    if getattr(function,'__isolated_completion_source_poll__',False):
        raise ValueError('completion source candidate already installed')
    source=reference(inspect.getsourcefile(function))
    manifest=json.loads(Path(os.environ['INTEGRATED_SOURCE_MANIFEST']).read_bytes())
    if manifest['canonical_source_sha256'].get(source['path'])!=source['sha256']:
        raise ValueError('original callback source is not frozen')
    before,after,proof=derive_source(function)
    original_error=function.__globals__.get('ObservationPathError')
    if not isinstance(original_error,type) or not issubclass(original_error,Exception):
        raise ValueError('original completion rejection type required')
    output.mkdir();candidate=output/'isolated_record_completed_controller_reference.py';candidate.write_text(after)
    patch=output/'completion_source_poll.patch';patch.write_text(''.join(difflib.unified_diff(
        before.splitlines(True),after.splitlines(True),fromfile='original_completion',tofile='isolated_completion')))
    context=dict(function.__globals__);context.update(
        _isolated_completion_polls=_isolated_completion_polls,
        _isolated_completion_check_deadline=_isolated_completion_check_deadline)
    exec(compile(after,str(candidate),'exec'),context);copied=context[function.__name__]
    adapter=SimpleNamespace(budget=float(real_wall_budget_sec),wall_clock=wall_clock or _REAL_MONOTONIC,
        original_error=original_error)
    lock=threading.RLock();active=[0];sequence=[0]
    had_instance='_record_completed_controller_reference' in vars(node)
    prior=vars(node).get('_record_completed_controller_reference')
    @wraps(function)
    def adapted(self,plan):
        with lock:
            if active[0] or getattr(_ACTIVE,'call',None) is not None:
                raise CompletionPollError('SIM_COMPLETION_CONCURRENT_CALLBACK_UNSUPPORTED')
            active[0]=1;sequence[0]+=1;number=sequence[0]
        call=SimpleNamespace(node=self,lease=getattr(self,'_physical_reference_lease',None),scope=None,
            wall_started=adapter.wall_clock(),adapter=adapter)
        _ACTIVE.call=call;row=dict(schema=1,policy=POLICY,callback_invoked=True,
            original_callback_routing_verified=self._record_completed_controller_reference is installed,
            planner_routes=[name for name,value in _planner_routes(self,installed)],
            real_wall_budget_sec=adapter.budget,outcome='original_callback_incomplete',
            physical_steps_advanced_by_candidate=0,source_timestamps_changed=False)
        try:
            value=copied(self,plan);row['outcome']='original_callback_returned';return value
        except BaseException as exc:
            row['exception_type']=type(exc).__name__;reason=str(exc)
            row['reason_code']=reason if len(reason)<128 and reason.startswith(('SIM_COMPLETION_','PHYSICAL_COMPLETION_')) else 'ORIGINAL_CALLBACK_REJECTED'
            raise
        finally:
            row['real_wall_elapsed_sec']=adapter.wall_clock()-call.wall_started
            row['source_wait']=None if call.scope is None else call.scope.report()
            _ACTIVE.call=None
            try:write_new(output/('%06d.json'%number),row)
            finally:
                with lock:active[0]=0
    adapted.__isolated_completion_source_poll__=True
    installed=MethodType(adapted,node);existing=_planner_routes(node,original)
    node._record_completed_controller_reference=installed
    for name,planner in existing:planner.controller_reference_completion_callback=installed
    write_new(output/'configuration.json',dict(schema=1,policy=POLICY,enabled=True,default='off',
        scope=dict(qualified_phase=True,virtual_execution=True,task_clock='physics'),
        original_source=source,original_handler_sha256=hashlib.sha256(before.encode()).hexdigest(),
        candidate_source=reference(candidate),adapter_source=reference(__file__),patch=reference(patch),proof=proof,
        existing_planner_routes=[name for name,planner in existing],real_wall_budget_sec=adapter.budget,
        original_numeric_half_second_limit=.5,states_and_query_unchanged=True,
        source_time_advanced=False,stationary_synthesized=False,production_class_modified=False,
        lift_tested=False,hardware_connected=False,simulation_phase_success=None))
    def restore():
        with lock:
            if active[0] or node._record_completed_controller_reference is not installed:
                raise RuntimeError('cannot restore active or replaced completion callback')
            for name,planner in _planner_routes(node,installed):
                planner.controller_reference_completion_callback=original
            if had_instance:node._record_completed_controller_reference=prior
            else:del node._record_completed_controller_reference
    return restore
