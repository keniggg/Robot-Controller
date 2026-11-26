"""DRAFT explicit source-step terminal drain; never changes task success.

Only an authenticated original inactive state AND its original task event,
actually delivered by the existing transport, end this bounded hold. No world
truth is read here. Default scope is off. Root must freeze/test before use.
"""
import hashlib
import io
import json
import math
import os
from pathlib import Path
import threading
import types
from copy import deepcopy
from collections import deque
import time

from .evidence import checked_path,reference,write_new
from .transport import UnavailableBoundary

STOP='SIMULATION_CLOSURE_ENDPOINT_REQUESTED'
MESSAGE='SIMULATION_CLOSURE_ENDPOINT: awaiting independent MuJoCo contact/chain evaluation; no lift'
RELEASE='execution slot released: '+MESSAGE


def need(value,why):
    if not value: raise ValueError('CLOSURE_TERMINAL_HANDOFF: '+why)


def validate_scope(args):
    enabled=getattr(args,'closure_endpoint_handshake_candidate',False)
    need(type(enabled) is bool,'explicit boolean opt-in required')
    if not enabled:return False
    need(all(getattr(args,k,None) is True for k in ('closure_phase_study','virtual_execution','qualify_stability')),
         'independent virtual closure study required')
    need(bool(getattr(args,'closure_phase_qualification',None)) and bool(getattr(args,'production_graph_config',None))
         and getattr(args,'task_clock',None)=='physics' and type(getattr(args,'rounds',None)) is int and args.rounds==1,
         'qualified one-round physical-source task required')
    need(not any(getattr(args,k,None) for k in ('audit_only','initial_checkpoint','trajectory_component','motion_stage','main_motion_speed_component')),
         'component/initialization substitution excluded')
    return True


class ClosureEndpointHandoff:
    def __init__(self,graph,output):
        need(os.environ.get('INTEGRATED_SANDBOX')=='1','kernel isolation required')
        e=graph.execution;b=graph.bus
        need(e is not None and b.task_clock is not None,'actual virtual execution/source clock required')
        need(graph.twin_boundary.closure_phase and graph.twin_boundary.available
             and graph.twin_boundary.evaluator.phase_qualified,'qualified phase boundary required')
        need(e.step_ns==2_000_000 and e.command_period==20_000_000
             and b.minimum_delivery_delay_ns==2_000_000,'frozen2ms step/delay and20ms source command period required')
        self.graph=graph;self.output=Path(output);self.output.mkdir();self.lock=threading.RLock()
        self.period_ns=e.command_period;self.step_ns=e.step_ns;self.cap_steps=self.period_ns//self.step_ns
        need(self.cap_steps==10,'one source command period must equal ten actual steps')
        self.pending=None;self.first=None;self.state=None;self.event=None;self.ack=None;self.stop=None
        self.captured=None;self.original_finish=None;self.capture_wrapper=None
        self.history=deque(maxlen=16)
        from alicia_flexible_grasp_supervisor.msg import GraspState
        from std_msgs.msg import String
        with b.node('/simulation_closure_terminal_handoff'):
            self.subscriptions=[b.subscriber('/grasp/state',GraspState,self.on_state),
                                b.subscriber('/grasp/task_event',String,self.on_event)]
        write_new(self.output/'configuration.json',dict(kind='bounded_actual_source_terminal_handoff',
            source=reference(__file__),source_period_ns=self.period_ns,maximum_extra_actual_steps=self.cap_steps,
            anchor='first owner next_command that observes pending; original request and first observed source recorded separately',
            real_message_delivery_delay_ns=b.minimum_delivery_delay_ns,clock_advanced_by_adapter=False,
            task_success_changed=False,lift_tested=False,world_truth_received=False,
            qualified_closure_phase_adapter_changed=False))
        self.install_capture()

    def install_capture(self):
        """Capture the original invocation before its original finalizer clears it."""
        task=self.graph.nodes['task'];original=task._finish_grasp_without_lift
        self.original_finish=original
        def captured_finish(owner,plan,gcfg):
            self.capture(plan)
            # The qualified adapter retains all original checks/endpoint write,
            # state publication, arguments and False return without alteration.
            return original(plan,gcfg)
        self.capture_wrapper=types.MethodType(captured_finish,task)
        task._finish_grasp_without_lift=self.capture_wrapper

    def capture(self,plan):
        task=self.graph.nodes['task']
        with task._task_event_lock:
            run=deepcopy(getattr(task,'_task_event_run',None))
        with self.lock:
            need(self.captured is None and self.graph.closure_endpoint is None,'different/repeated finisher invocation')
            current=getattr(task,'_bound_execution_plan',None)
            need(current is not None and str(current.plan_id)==str(plan.plan_id)
                 and getattr(task,'_bound_execution_plan_id',None)==str(plan.plan_id),
                 'actual current replanned task binding required before original finisher')
            actual=io.BytesIO();current.serialize(actual);wire=io.BytesIO();plan.serialize(wire)
            need(actual.getvalue()==wire.getvalue(),'finisher/current replanned plan wire differs')
            need(isinstance(run,dict) and isinstance(run.get('task_run_id'),str) and bool(run['task_run_id'])
                 and type(run.get('event_seq')) is int and run['event_seq']>=0
                 and isinstance(run.get('selection'),dict),'actual invocation/event cursor required')
            initial=self.graph.original_start_plan_id
            need(isinstance(initial,str) and bool(initial),'actual original start request absent')
            self.captured=dict(plan_id=str(plan.plan_id),plan_wire_sha256=hashlib.sha256(wire.getvalue()).hexdigest(),
                plan_wire_hex=wire.getvalue().hex(),task_run_id=run['task_run_id'],selection=run['selection'],
                event_seq=run['event_seq'],original_start_plan_id=initial,
                captured_source_ns=self.graph.bus.now_ns,wall_monotonic_ns=time.monotonic_ns())
            write_new(self.output/'original_finisher_capture.json',self.captured)

    def restore_capture(self):
        if self.capture_wrapper is None:return
        task=self.graph.nodes['task']
        need(task._finish_grasp_without_lift is self.capture_wrapper,'outer finisher capture binding changed')
        task._finish_grasp_without_lift=self.original_finish
        self.capture_wrapper=None

    def _lazy_begin(self):
        endpoint=self.graph.closure_endpoint
        if endpoint is not None and self.pending is None:self.begin(endpoint)

    def begin(self,endpoint,plan=None):
        with self.lock:
            if self.pending is not None:
                need(self.pending['endpoint']==endpoint,'different second endpoint')
                if plan is not None:need(self.pending['plan_id']==str(plan.plan_id),'different second plan')
                return
            need(self.graph.closure_endpoint==endpoint,'original adapter endpoint/reference required')
            doc=json.loads(checked_path(endpoint).read_bytes());e=self.graph.execution;c=self.captured
            need(c is not None,'original finisher invocation was not captured')
            need(doc['kind']=='simulation_closure_endpoint_requested' and doc['plan_id']==c['plan_id']
                 and doc['plan_wire']['sha256']==c['plan_wire_sha256'],
                 'original endpoint/captured replanned plan differs')
            need(checked_path(doc['plan_wire']).read_bytes()==bytes.fromhex(c['plan_wire_hex']),
                 'original endpoint/captured complete plan wire differs')
            need(type(doc['source_stamp_ns']) is int and doc['source_stamp_ns']>=c['captured_source_ns']
                 and doc['source_stamp_ns']<=self.graph.bus.now_ns,'original endpoint request/source differs')
            if plan is not None:need(str(plan.plan_id)==c['plan_id'],'optional plan differs')
            with e.lock:
                need(e.active is None,'new/inflight action forbidden at closure endpoint')
                held=e.written.copy()
                need(e.pending is None or (e.pending['target'].tobytes()==held.tobytes()
                     and e.pending['motion'] is False),'uncommitted changed control at endpoint')
            self.held=held
            self.pending=dict(endpoint=endpoint,plan_id=doc['plan_id'],plan_wire=doc['plan_wire'],
                task_run_id=c['task_run_id'],selection=deepcopy(c['selection']),event_seq=c['event_seq'],
                original_start_plan_id=c['original_start_plan_id'],finisher_capture=reference(self.output/'original_finisher_capture.json'),
                request_source_ns=doc['source_stamp_ns'],armed_source_ns=self.graph.bus.now_ns,
                held_control=held.tolist(),wall_monotonic_ns=time.monotonic_ns())
            write_new(self.output/'pending.json',self.pending)
            # These are observations already delivered by the real transport;
            # preserve their original publication/delivery stamps and wire bytes.
            for observed in tuple(self.history):self._consider(observed)

    def _receive(self,kind,message,payload):
        with self.lock:
            if self.stop is not None:return
            raw=io.BytesIO();message.serialize(raw)
            observed=dict(kind=kind,source_stamp_ns=payload.get('stamp_ns'),delivered_source_ns=self.graph.bus.now_ns,
                callerid=getattr(message,'_connection_header',{}).get('callerid',''),payload=payload,
                wire_sha256=hashlib.sha256(raw.getvalue()).hexdigest(),wire_hex=raw.getvalue().hex(),
                delivered_wall_monotonic_ns=time.monotonic_ns())
            self.history.append(observed)
            if self.pending is not None:self._consider(observed)

    def _consider(self,observed):
        if self.ack is not None:return
        payload=observed['payload'];stamp=observed['source_stamp_ns'];kind=observed['kind']
        if (observed['callerid']!='/mode_aware_grasp_task' or type(stamp) is not int
                or stamp<self.pending['request_source_ns']
                or observed['delivered_source_ns']-stamp<self.graph.bus.minimum_delivery_delay_ns
                or payload.get('active') is not False or payload.get('success') is not False
                or payload.get('stage')!=10 or payload.get('state')!='HOLDING' or payload.get('message')!=RELEASE):return
        if kind=='event' and (payload.get('kind')!='grasp_task_event_v1'
                or payload.get('schema_version')!=1 or payload.get('authority')!='diagnostic_only'
                or payload.get('execution_authorized') is not False
                or payload.get('task_run_id')!=self.pending['task_run_id']
                or payload.get('selection')!=self.pending['selection']
                or type(payload.get('event_seq')) is not int or payload['event_seq']<=self.pending['event_seq']):return
        setattr(self,kind,observed)
        if self.state and self.event:
            keys=('stamp_ns','stage','state','active','success','message')
            if not all(self.state['payload'][k]==self.event['payload'][k] for k in keys):return
            if self.graph.nodes['task'].active is not False:return
            self.ack=dict(state=self.state,event=self.event,pending=self.pending,
                acknowledged_source_ns=self.graph.bus.now_ns,clock_advanced_by_adapter=False,new_physical_steps_by_adapter=0)
            write_new(self.output/'actual_inactive_delivery.json',self.ack)

    def on_state(self,message):
        self._receive('state',message,dict(stamp_ns=message.header.stamp.to_nsec(),stage=int(message.stage),
            state=message.state,active=bool(message.active),success=bool(message.success),message=message.message))

    def on_event(self,message):
        self._receive('event',message,json.loads(message.data))

    def _guard(self,sim_time,real_steps):
        need(self.pending is not None,'pending endpoint required')
        need(not self.graph.bus.stop_requested,'source shutdown cannot grant terminal completion')
        need(self.graph.closure_endpoint==self.pending['endpoint'],'endpoint owner/reference changed')
        need(type(real_steps) is int and real_steps>=0,'actual owner step count required')
        need(self.graph.bus.now_ns==self.graph.epoch+round(float(sim_time)*1e9),'actual source/owner time differs')
        need(self.graph.phase() in ('COMPLIANT_CLOSE','HOLDING') and self.graph.execution.active is None,'new action/lift/stage forbidden')
        need(self.graph.execution.written.tobytes()==self.held.tobytes(),'retained actual control changed')
        e=self.graph.execution
        need(e.pending is None or (e.pending['target'].tobytes()==self.held.tobytes() and e.pending['motion'] is False),'changed pending motion/control forbidden')
        need(self.graph.np.isfinite(e.command_velocity).all() and not self.graph.np.any(e.command_velocity),'nonzero retained commanded velocity forbidden')
        if self.first:
            count=real_steps-self.first['real_steps'];elapsed=self.graph.bus.now_ns-self.first['source_ns']
            need(0<=count<=self.cap_steps and elapsed==count*self.step_ns,'terminal drain exceeded one original command period')

    def before_next(self,sim_time,real_steps):
        with self.lock:
            self._lazy_begin()
            if self.pending is None:return False
            if self.first is None:
                self.first=dict(real_steps=real_steps,source_ns=self.graph.bus.now_ns,
                    request_source_ns=self.pending['request_source_ns'],wall_monotonic_ns=time.monotonic_ns())
                write_new(self.output/'first_owner_observation.json',self.first)
            self._guard(sim_time,real_steps)
            if self.ack is not None and self.allow_response(self.graph.start_response):
                if self.stop is None:
                    self.stop=write_new(self.output/'completed.json',dict(kind='source_step_terminal_handoff_completed',
                        pending=self.pending,first_owner=self.first,actual_inactive_delivery=reference(self.output/'actual_inactive_delivery.json'),
                        last_real_steps=real_steps,last_source_ns=self.graph.bus.now_ns,
                        extra_actual_steps=real_steps-self.first['real_steps'],maximum_actual_steps=self.cap_steps,
                        original_phase_success_response=False,task_success_changed=False,original_response=self.graph.start_response))
                raise UnavailableBoundary(STOP)
            if real_steps-self.first['real_steps']>=self.cap_steps:
                raise UnavailableBoundary('SIMULATION_CLOSURE_TERMINAL_HANDOFF_EXPIRED')
            return True

    def verify_command(self,value):
        with self.lock:
            if self.pending is None:return
            q=self.graph.np.asarray(value,dtype=self.graph.np.float64)
            need(q.shape==(8,) and self.graph.np.isfinite(q).all() and q.tobytes()==self.held.tobytes(),'new control while terminal drain pending')
            p=self.graph.execution.pending
            need(p is not None and p['target'].tobytes()==self.held.tobytes() and p['motion'] is False,'new pending motion forbidden')
            need(not self.graph.np.any(self.graph.execution.command_velocity),'new commanded velocity forbidden')

    def observe_update(self,sim_time,real_steps,held):
        with self.lock:
            self._lazy_begin()
            if self.pending is None:return
            self._guard(sim_time,real_steps)
            q=self.graph.np.asarray(held,dtype=self.graph.np.float64)
            need(q.shape==(8,) and self.graph.np.isfinite(q).all() and q.tobytes()==self.held.tobytes(),'actual owner control changed during terminal drain')

    def allow_response(self,response):
        return bool(self.pending is not None and isinstance(response,dict) and response.get('success') is False
            and response.get('message')==MESSAGE and response.get('plan_id')==self.pending['original_start_plan_id'])

    def allow_finished_attempt(self):
        attempt=self.graph.attempt
        return bool(self.allow_response(self.graph.start_response) and attempt and attempt.finished
            and attempt.returncode==6 and attempt.error is None)

    def expected_stop(self,operation,error):
        return bool(operation=='next_command' and type(error) is UnavailableBoundary and str(error)==STOP
            and self.pending is not None and self.ack is not None and self.stop is not None
            and self.graph.phase()=='HOLDING' and self.graph.nodes['task'].active is False)


def expected_control_stop(graph,operation,error):
    """The actual child classification predicate, separately testable."""
    handoff=getattr(graph,'endpoint_handoff',None)
    return bool(type(handoff) is ClosureEndpointHandoff and handoff.expected_stop(operation,error))
