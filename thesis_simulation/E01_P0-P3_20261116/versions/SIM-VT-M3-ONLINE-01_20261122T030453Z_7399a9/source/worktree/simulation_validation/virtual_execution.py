"""Bounded local actuator transport for the unchanged production task graph.

This class owns command/reference state only. It has no MuJoCo model/data,
object identity, object pose, contacts, images, device or network handle. The
physics owner must apply the returned references with its unchanged bounded
actuators, commit the actual write, call mj_step, and then observe real feedback.
Action success is determined from accepted measured state and the original
configured goal/path tolerances; a command submission is never a success.
"""
from copy import deepcopy
import json
import math
from pathlib import Path
import threading
import time
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np

from .evidence import reference,write_new
from .trajectory_component import ARM,SourceSpline,hold_point
from .transport import UnavailableBoundary
from .virtual_execution_reference import PhysicalReferenceEndpoints,serialized
from .gated_reference_coordinate import GatedReferenceCoordinate

ACTION='/alicia_controller/follow_joint_trajectory'
DRIVER='/alicia_d_driver_node'
HARDWARE='/bessica_d_hw_interface'
GATEWAY='/motion_gateway'
TERMINAL={2,3,4,5,8,9}


def point(q,v=None,a=None):
    p=hold_point(q)
    if v is not None:p.velocities=list(v)
    if a is not None:p.accelerations=list(a)
    return p


def sampled(curve,seconds):
    """Original production Noetic polynomial, including its acceleration."""
    from alicia_flexible_grasp.robot.observation_path_guard import _polynomial
    q,v=curve.sample(seconds)
    if seconds>=curve.duration:return q,v,np.zeros(6)
    for lo,hi,c in curve.segments:
        if seconds<hi:
            derivative=c[:,2:]*np.arange(2,6)*np.arange(1,5)
            return q,v,_polynomial(derivative,(seconds-lo)/(hi-lo))/(hi-lo)**2
    raise RuntimeError('uncovered controller polynomial')


class StoppingCurve:
    """The original Noetic stopping-hold polynomial, including moving starts.

    SourceSpline's proof requires a stationary observation-plan baseline. A
    cancel is a controller stopping operation and necessarily starts at the
    actual desired velocity. Keep that production proof unchanged and use the
    Noetic stop construction separately, with original Bernstein speed bounds.
    """
    def __init__(self,desired,duration,limits):
        from alicia_flexible_grasp.robot.observation_path_guard import segment_coefficients,_polynomial,_derivative_bound
        self.duration=float(duration)
        if not math.isfinite(self.duration) or self.duration<=0:raise ValueError('invalid original stop duration')
        a=point(desired.positions,desired.velocities,[0.]*6)
        b=point(a.positions,[-v for v in a.velocities],[0.]*6)
        c=segment_coefficients(a,b,2.*self.duration,6)
        finish=point(_polynomial(c,.5),_polynomial(c[:,1:]*np.arange(1,6),.5)/(2.*self.duration),
            _polynomial(c[:,2:]*np.arange(2,6)*np.arange(1,5),.5)/(2.*self.duration)**2)
        coefficients=segment_coefficients(a,finish,self.duration,6)
        self.initial=np.asarray(a.positions,float);self.final=np.asarray(finish.positions,float)
        self.segments=[(0.,self.duration,coefficients)]
        ceiling=np.array([limits[n] for n in ARM]);queue=[(0.,1.,0)];checks=0
        while queue:
            lo,hi,depth=queue.pop();checks+=1
            bound=_derivative_bound(coefficients,lo,hi)/self.duration
            if np.all(bound<=ceiling+1e-12):continue
            if depth>=20 or checks>=8192:
                raise ValueError('original stopping curve cannot certify unchanged speed limit')
            midpoint=(lo+hi)/2.;queue.extend(((lo,midpoint,depth+1),(midpoint,hi,depth+1)))

    def sample(self,seconds):
        from alicia_flexible_grasp.robot.observation_path_guard import _polynomial
        if not math.isfinite(seconds) or seconds<0.:raise ValueError('invalid stopping sample time')
        if seconds>=self.duration:return self.final.copy(),np.zeros(6)
        c=self.segments[0][2];s=seconds/self.duration
        return _polynomial(c,s),_polynomial(c[:,1:]*np.arange(1,6),s)/self.duration


class LocalActionClient:
    """Only the actual local FollowJointTrajectory protocol is implemented."""
    def __init__(self,owner,name,kind):
        from control_msgs.msg import FollowJointTrajectoryAction,FollowJointTrajectoryActionGoal
        from actionlib_msgs.msg import GoalID
        if name!=ACTION or kind is not FollowJointTrajectoryAction:
            raise UnavailableBoundary('UNSUPPORTED_LOCAL_ACTION:'+str(name))
        self.owner=owner;self.bus=owner.bus;self.name=name;self.goal_id=None;self.gh=None
        self.sequence=0;self.caller=getattr(self.bus.owner,'name','')
        with self.bus.node(self.caller):
            publisher=self.bus.publisher(name+'/goal',FollowJointTrajectoryActionGoal)
            cancel=self.bus.publisher(name+'/cancel',GoalID)
        def publish(envelope):
            self.owner.bind_source_speed(envelope,self.caller)
            publisher.publish(envelope)
        manager=SimpleNamespace(send_goal_fn=publish)
        manager.register_send_goal_fn=lambda callback:setattr(manager,'send_goal_fn',callback)
        self.action_client=SimpleNamespace(manager=manager,pub_cancel=cancel)

    def wait_for_server(self,timeout=None):
        return not self.owner.closed and self.owner.controllers['alicia_controller']=='running'

    def send_goal(self,goal,done_cb=None,active_cb=None,feedback_cb=None):
        from control_msgs.msg import FollowJointTrajectoryActionGoal
        with self.owner.lock:
            self.owner.client_sequence+=1;serial=self.owner.client_sequence
        envelope=FollowJointTrajectoryActionGoal();envelope.header.stamp=self.bus.rospy.Time.now()
        envelope.header.seq=serial;envelope.goal_id.stamp=envelope.header.stamp
        envelope.goal_id.id='%s-isolated-%d-%d'%(self.caller,serial,self.bus.now_ns)
        envelope.goal=deepcopy(goal)
        self.goal_id=envelope.goal_id.id;self.gh=SimpleNamespace(goal_id=deepcopy(envelope.goal_id))
        if any(cb is not None for cb in (done_cb,active_cb,feedback_cb)):
            raise UnavailableBoundary('LOCAL_ACTION_CALLBACK_API_UNIMPLEMENTED')
        self.action_client.manager.send_goal_fn(envelope)

    def get_state(self):
        with self.owner.lock:
            record=self.owner.goals.get(self.goal_id)
            return record['state'] if record is not None else 0

    def get_result(self):
        with self.owner.lock:
            record=self.owner.goals.get(self.goal_id)
            return deepcopy(record['result']) if record is not None and record['state'] in TERMINAL else None

    def wait_for_result(self,timeout=None):
        seconds=timeout.to_sec() if timeout is not None else 0.
        # ROS waits advance only with the physics clock; the short condition
        # wake also observes shutdown and actual action terminal transitions.
        deadline=self.bus.now_ns+round(seconds*1e9) if seconds>0 else None
        with self.owner.condition:
            while not self.bus.stop_requested and self.get_state() not in TERMINAL:
                if deadline is not None and self.bus.now_ns>=deadline:return False
                self.owner.condition.wait(.02)
            return self.get_state() in TERMINAL

    def cancel_goal(self):
        from actionlib_msgs.msg import GoalID
        if self.goal_id:self.action_client.pub_cancel.publish(GoalID(id=self.goal_id,stamp=self.bus.rospy.Time(0)))


class VirtualExecution:
    def __init__(self,bus,parameters,output,driver,initial_targets,timestep_sec,*,reference_write_barrier_candidate=False,
                 arm_write_barrier_candidate=False):
        if type(reference_write_barrier_candidate) is not bool:
            raise ValueError('explicit boolean reference write barrier candidate required')
        if type(arm_write_barrier_candidate) is not bool:
            raise ValueError('explicit boolean ARM write barrier candidate required')
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Bool
        from trajectory_msgs.msg import JointTrajectory
        from control_msgs.msg import (JointTrajectoryControllerState,
            FollowJointTrajectoryActionGoal,FollowJointTrajectoryActionResult)
        from actionlib_msgs.msg import GoalID,GoalStatusArray
        from controller_manager_msgs.srv import ListControllers,SwitchController
        self.bus=bus;self.parameters=parameters;self.driver=driver;self.output=Path(output);self.output.mkdir()
        self.driver.external_command_commit=True
        self.lock=threading.RLock();self.condition=threading.Condition(self.lock)
        self.closed=False;self.client_sequence=0;self.goals={};self.active=None
        self.timestep=float(timestep_sec);self.epoch=bus.now_ns;self.step_ns=round(self.timestep*1e9)
        if not 0.<self.timestep<=.02:raise ValueError('bounded physical control timestep required')
        self.targets=np.asarray(initial_targets,float).copy()
        if self.targets.shape!=(8,) or not np.isfinite(self.targets).all():raise ValueError('eight actual initial targets required')
        self.written=self.targets.copy();self.write_stamp=0;self.write_step=-1;self.last_observed_step=0
        self.requested_targets=self.targets.copy()
        self.last_transmit=-1;self.command_period=round(1e9/float(parameters['/alicia_d_driver_node/command_rate_hz']))
        self.reference_write_barrier_candidate=reference_write_barrier_candidate
        self.reference_write_barrier_active=False;self.reference_write_barrier_suppressed=0
        self.arm_write_barrier_candidate=arm_write_barrier_candidate;self.arm_write_barrier=None
        self.arm_write_barrier_suppressed=0
        self.last_control_sample=-1
        self.keepalive_period=round(1e9/float(parameters['/alicia_d_driver_node/command_keepalive_rate_hz']))
        if self.keepalive_period<self.command_period:raise ValueError('keepalive exceeds source command rate')
        self.desired=point(self.targets[:6]);self.curve=None;self.curve_start=0
        self.command_velocity=np.zeros(8);self.pending=None;self.last_feedback=None
        self.last_feedback_velocity=None;self.last_feedback_physical_step=None
        self.gripper_curve=None;self.gripper_start=0;self.gripper_goal=float(self.targets[7]-self.targets[6])
        self.last_state_pub=-1;self.last_action_pub=-1;self.last_goal_sequence=0
        self.manual=bool(parameters['/gui/joint_direct_mode']);self.controllers={'alicia_controller':'running','hand_controller':'running'}
        self.registrations=[];self.events=(self.output/'events.jsonl').open('x',buffering=1)
        self.constraints={name:parameters['/alicia_controller/constraints/'+name] for name in ('goal_time','stopped_velocity_tolerance')}
        for name in ARM:self.constraints[name]={key:parameters['/alicia_controller/constraints/'+name+'/'+key] for key in ('trajectory','goal')}
        cap=float(parameters['/robot/strict_execution_max_joint_velocity_rad_s'])
        self.speed={name:min(cap,float(parameters.get('/robot/strict_execution_joint_velocity_limits_rad_s/'+name,cap))) for name in ARM}
        self.curve_speed=dict(self.speed)
        self.speed_profiles=None;self.goal_speed_bindings={}
        self.stop_duration=float(parameters['/alicia_controller/stop_trajectory_duration'])
        self.state_period=round(1e9/float(parameters['/alicia_controller/state_publish_rate']))
        self.status_period=round(1e9/float(parameters['/alicia_controller/action_monitor_rate']))
        root=ET.fromstring(parameters['/robot_description']);joints={j.get('name'):j for j in root.findall('joint')}
        self.arm_limits=np.array([[float(joints[n].find('limit').get(k)) for k in ('lower','upper')] for n in ARM])
        self._validate_targets(self.targets)
        self.reference=PhysicalReferenceEndpoints(bus,parameters,self.output/'physical_reference')
        with bus.node(HARDWARE):
            self.state_pub=bus.publisher('/alicia_controller/state',JointTrajectoryControllerState)
            self.hand_state_pub=bus.publisher('/hand_controller/state',JointTrajectoryControllerState)
            self.status_pub=bus.publisher(ACTION+'/status',GoalStatusArray)
            self.result_pub=bus.publisher(ACTION+'/result',FollowJointTrajectoryActionResult)
            for topic,kind,callback in ((ACTION+'/goal',FollowJointTrajectoryActionGoal,self._goal),
                (ACTION+'/cancel',GoalID,self._cancel),('/alicia_controller/command',JointTrajectory,self._trajectory_command),
                ('/joint_commands',JointState,self._joint_command),('/alicia_d/accepted_joint_states',JointState,self._feedback),
                ('/gui/joint_direct_mode',Bool,self._manual)):
                self.registrations.append(bus.subscriber(topic,kind,callback))
            self.registrations.append(bus.rospy.Service('/controller_manager/list_controllers',ListControllers,self._list_controllers))
            self.registrations.append(bus.rospy.Service('/controller_manager/switch_controller',SwitchController,self._switch_controllers))
        # The isolated operator's initial ownership is a real local message,
        # matching the frozen initial_mode parameter; it is not a drive enable.
        with bus.node('/isolated_operator'):
            bus.publisher('/gui/joint_direct_mode',Bool,latch=True).publish(Bool(self.manual))
        import actionlib
        self.saved_action_client=actionlib.SimpleActionClient
        actionlib.SimpleActionClient=lambda name,kind:LocalActionClient(self,name,kind)
        write_new(self.output/'configuration.json',dict(schema=1,source=reference(Path(__file__)),
            kind='isolated_virtual_execution_transport',hardware_connected=False,ros_master_connected=False,
            physical_state_owner='external mj_step owner; this adapter owns no model/data',
            expected_controller='unchanged finite position actuators; no qpos/qvel writes',
            feedback='actual accepted sdk_measured virtual samples; no target truth',
            measurement_model=getattr(driver,'measurement_model','continuous'),
            controller_velocity_observation='separate actual post-mj_step qvel bound to the exact accepted source stamp; not SDK velocity; original stopped-speed threshold retained',
            constraints=self.constraints,speed_limits_rad_s=self.speed,timestep_sec=self.timestep,
            command_rate_hz=1e9/self.command_period,
            unchanged_command_keepalive_rate_hz=1e9/self.keepalive_period,
            reference_write_barrier_candidate=reference_write_barrier_candidate,
            arm_write_barrier_candidate=arm_write_barrier_candidate,
            reference_write_barrier_semantics='optional same-word SDK commits suppressed only at a current paired original transaction gate; candidate scheduling differs from production',
            gripper_interpolation='original Noetic spline over frozen open_wait_sec/simple_close_wait_sec; virtual driver assumption, not calibrated firmware',
            command_codec='original SDK encode/decode BEFORE actuator write; six arm words 0..4095 and gap through source meter/100deg/0..1000 mapping',
            command_receipts='exact decoded values actually written; raw requested targets retained separately',
            physical_reference='unchanged dual PhysicalReferenceRos over socket-free local facade',
            unsupported=['real hardware/SDK network','manual direct editing','endpoint trim service','hand action',
                'arbitrary direct arm motion','noncanonical/partial arm trajectories','action callback API'],
            complete_task_ready=False,success=None))

    def _event(self,event,**fields):
        self.events.write(json.dumps(dict(event=event,source_ns=self.bus.now_ns,wall_monotonic_ns=time.monotonic_ns(),**fields),allow_nan=False)+'\n')

    def _validate_targets(self,q):
        if (np.asarray(q).shape!=(8,) or not np.isfinite(q).all() or
            np.any(q[:6]<self.arm_limits[:,0]) or np.any(q[:6]>self.arm_limits[:,1]) or
            not -.025<=q[6]<=0. or not 0.<=q[7]<=.025 or abs(q[6]+q[7])>1e-12):
            raise ValueError('virtual target outside unchanged joint/aperture limits')

    def _feedback(self,message):
        if message.header.frame_id!='sdk_measured' or tuple(message.name)!=ARM+('right_finger',):
            raise ValueError('accepted feedback contract changed')
        if len(message.position)!=7 or not np.isfinite(message.position).all():
            raise ValueError('incomplete actual accepted feedback')
        physical_step=None
        if getattr(self.driver,'measurement_model','continuous')=='sdk_encoder':
            if getattr(message,'_connection_header',{}).get('callerid','')!='/alicia_d_driver_node':
                raise ValueError('SDK encoder sample caller provenance rejected')
            if message.velocity:raise ValueError('SDK encoder feedback has no velocity field')
            velocity,physical_step=self.driver.physical_velocity_sample(
                message.header.stamp.to_nsec(),message.position)
        else:velocity=np.asarray(message.velocity,float)
        if len(velocity)!=7 or not np.isfinite(velocity).all():
            raise ValueError('incomplete actual physical velocity observation')
        with self.lock:
            if self.last_feedback is not None and message.header.stamp<=self.last_feedback.header.stamp:
                raise ValueError('accepted execution feedback stamp reversed')
            self.last_feedback=deepcopy(message)
            self.last_feedback_velocity=np.asarray(velocity,float).copy()
            self.last_feedback_physical_step=physical_step
            if physical_step is not None:
                self._event('sdk_encoder_bound_to_independent_physical_velocity',
                    accepted_stamp_ns=message.header.stamp.to_nsec(),real_mj_step_calls=physical_step,
                    velocities=self.last_feedback_velocity.tolist(),sdk_velocity_present=False)

    def _manual(self,message):
        with self.lock:
            self.manual=bool(message.data)
            if self.manual:
                if self.active:self._finish(self.active,2,0,'manual ownership revoked local trajectory')
                self._stop()

    def _list_controllers(self,request):
        from controller_manager_msgs.msg import ControllerState,HardwareInterfaceResources
        from controller_manager_msgs.srv import ListControllersResponse
        with self.lock:
            result=ListControllersResponse()
            for name,state in self.controllers.items():
                row=ControllerState(name=name,state=state,type='position_controllers/JointTrajectoryController')
                resources=HardwareInterfaceResources(hardware_interface='hardware_interface::PositionJointInterface',
                    resources=list(ARM) if name=='alicia_controller' else ['right_finger'])
                row.claimed_resources=[resources];result.controller.append(row)
            return result

    def _switch_controllers(self,request):
        from controller_manager_msgs.srv import SwitchControllerResponse
        with self.lock:
            caller=getattr(request,'_connection_header',{}).get('callerid','')
            names=set(request.start_controllers)|set(request.stop_controllers)
            if caller!=GATEWAY or not names.issubset(self.controllers) or set(request.start_controllers)&set(request.stop_controllers):
                return SwitchControllerResponse(False)
            if request.stop_controllers and not self.reference.legacy():return SwitchControllerResponse(False)
            if 'alicia_controller' in request.stop_controllers:
                if self.active:self._finish(self.active,2,0,'controller stopped by gateway')
                self._stop()
            for name in request.stop_controllers:self.controllers[name]='stopped'
            for name in request.start_controllers:self.controllers[name]='running'
            self._event('controller_switch',start=list(request.start_controllers),stop=list(request.stop_controllers),caller=caller)
            return SwitchControllerResponse(True)

    def bind_source_speed(self,envelope,caller):
        """Optional action-local source proof; called after original before_send.

        The action wire and caller metadata stay untouched. Bind before its
        asynchronous delivery, while the original temporary planner scope is
        still active. A later action cannot inherit this curve's limits.
        """
        if self.speed_profiles is None:return
        if caller!=GATEWAY or getattr(self.bus.owner,'name','')!=GATEWAY:
            raise ValueError('source speed binding caller is not original gateway')
        with self.lock:
            identity=envelope.goal_id.id
            if (not identity or identity in self.goals or identity in self.goal_speed_bindings
                    or len(self.goal_speed_bindings)>=256):
                raise ValueError('source speed goal identity or queue bound rejected')
            profile=self.speed_profiles.capture(envelope,self.speed)
            digest=__import__('hashlib').sha256(serialized(envelope)).hexdigest()
            self.goal_speed_bindings[identity]=(digest,deepcopy(profile))
            self._event('source_speed_profile_bound',goal_id=identity,envelope_sha256=digest,profile=profile)

    def _trajectory(self,message,*,controller_hold=False,limits=None):
        from moveit_msgs.msg import RobotTrajectory
        if tuple(message.joint_names)!=ARM:raise ValueError('canonical complete six-joint trajectory required')
        if message.header.frame_id not in ('','base_link'):raise ValueError('unsupported trajectory frame')
        stamp=int(message.header.stamp.to_nsec())
        if stamp and stamp<self.bus.now_ns:raise ValueError('explicit trajectory header is old')
        plan=RobotTrajectory();plan.joint_trajectory=deepcopy(message)
        if len(message.points)==1:
            if (not controller_hold and
                not np.array_equal(np.asarray(message.points[0].positions),np.asarray(self.desired.positions))):
                raise ValueError('single-point action must preserve the exact stationary reference')
            # JTC accepts its ordinary one-point hold. Make its implicit
            # current desired t=0 bridge explicit only inside the sampler;
            # the original action/topic wire and all proof hashes stay exact.
            start=deepcopy(self.desired);start.time_from_start=self.bus.rospy.Duration(0)
            plan.joint_trajectory.points.insert(0,start)
        curve=SourceSpline(plan,deepcopy(self.desired),self.speed if limits is None else limits,scheduled_start_ns=stamp)
        for p in message.points:
            q=np.array(p.positions)
            if q.shape!=(6,) or np.any(q<self.arm_limits[:,0]) or np.any(q>self.arm_limits[:,1]):
                raise ValueError('trajectory waypoint violates original joint limit')
        return curve,max(self.bus.now_ns+self.step_ns,stamp)

    def _tolerances(self,goal):
        path=np.array([self.constraints[n]['trajectory'] for n in ARM],float)
        position=np.array([self.constraints[n]['goal'] for n in ARM],float)
        velocity=np.full(6,float(self.constraints['stopped_velocity_tolerance']))
        for rows,limits,is_goal in ((goal.path_tolerance,path,False),(goal.goal_tolerance,position,True)):
            seen=set()
            for row in rows:
                if row.name not in ARM or row.name in seen:raise ValueError('duplicate/unknown tolerance joint')
                seen.add(row.name);i=ARM.index(row.name)
                if not all(math.isfinite(v) and v>=0 for v in (row.position,row.velocity,row.acceleration)):
                    raise ValueError('invalid tolerance or unsupported removal')
                if row.acceleration or (not is_goal and row.velocity):raise ValueError('unsupported derivative tolerance')
                if row.position:
                    if row.position>limits[i]:raise ValueError('goal may not enlarge configured position tolerance')
                    limits[i]=row.position
                if is_goal and row.velocity:
                    if row.velocity>velocity[i]:raise ValueError('goal may not enlarge stopped velocity tolerance')
                    velocity[i]=row.velocity
        grace=goal.goal_time_tolerance.to_sec() or float(self.constraints['goal_time'])
        if not math.isfinite(grace) or not 0.<grace<=float(self.constraints['goal_time']):raise ValueError('invalid goal grace')
        return path,position,velocity,grace

    def _goal(self,envelope):
        from control_msgs.msg import FollowJointTrajectoryResult
        with self.lock:
            identity=envelope.goal_id.id;caller=getattr(envelope,'_connection_header',{}).get('callerid','')
            if not identity or identity in self.goals:raise ValueError('action identity missing or replayed')
            record=dict(envelope=deepcopy(envelope),state=0,result=None,caller=caller)
            self.goals[identity]=record
            try:
                if caller!=GATEWAY:raise ValueError('local trajectory owner is not original gateway')
                if self.manual or self.controllers['alicia_controller']!='running':raise ValueError('controller ownership unavailable')
                if not 0<envelope.goal_id.stamp.to_nsec()<=self.bus.now_ns:raise ValueError('action goal stamp invalid')
                limits=self.speed
                if self.speed_profiles is not None:
                    bound=self.goal_speed_bindings.pop(identity,None)
                    if bound is None or bound[0]!=__import__('hashlib').sha256(serialized(envelope)).hexdigest():
                        raise ValueError('exact source speed action binding missing or changed')
                    limits=bound[1]['limits'];record['source_speed_profile']=bound[1]
                curve,start=self._trajectory(envelope.goal.trajectory,limits=limits)
                record['tolerances']=self._tolerances(envelope.goal)
                if self.active:self._finish(self.active,2,0,'preempted by a new original gateway action')
                self.curve=curve;self.curve_start=start;self.active=identity
                self.curve_speed=dict(limits)
                record.update(state=1,start_ns=start,end_ns=start+round(curve.duration*1e9))
                self._event('action_accepted',goal_id=identity,caller=caller,start_ns=start,duration_sec=curve.duration,
                    envelope_sha256=__import__('hashlib').sha256(serialized(envelope)).hexdigest())
            except Exception as exc:
                self._finish(identity,5,FollowJointTrajectoryResult.INVALID_GOAL,str(exc))
            self.condition.notify_all()

    def _finish(self,identity,state,code,message):
        from control_msgs.msg import FollowJointTrajectoryActionResult,FollowJointTrajectoryResult
        record=self.goals[identity]
        if record['state'] in TERMINAL:return
        result=FollowJointTrajectoryResult(error_code=code,error_string=message)
        record.update(state=state,result=result,terminal_ns=self.bus.now_ns)
        envelope=FollowJointTrajectoryActionResult();envelope.header.stamp=self.bus.rospy.Time.now()
        envelope.status.goal_id=deepcopy(record['envelope'].goal_id);envelope.status.status=state;envelope.status.text=message
        envelope.result=result;self.result_pub.publish(envelope)
        if self.active==identity:self.active=None
        self._event('action_terminal',goal_id=identity,state=state,error_code=code,message=message,
            actual_feedback_stamp_ns=self.last_feedback.header.stamp.to_nsec() if self.last_feedback else None,
            independent_velocity_real_step=self.last_feedback_physical_step,
            actual_mj_step_count=self.last_observed_step)
        self.condition.notify_all()

    def _stop(self):
        """Noetic stopping hold from desired state; no measured-q rebasing."""
        self.curve=StoppingCurve(self.desired,self.stop_duration,self._current_speed());self.curve_start=self.bus.now_ns+self.step_ns
        self._event('actual_controller_stop_installed',duration_sec=self.stop_duration)

    def _current_speed(self):
        return self.curve_speed if getattr(self,'speed_profiles',None) is not None else self.speed

    def _cancel(self,message):
        with self.lock:
            caller=getattr(message,'_connection_header',{}).get('callerid','')
            if caller!=GATEWAY:raise ValueError('action cancellation owner mismatch')
            if not message.id:raise UnavailableBoundary('BROAD_ACTION_CANCELLATION_UNSUPPORTED')
            record=self.goals.get(message.id)
            if record is None or record['state'] in TERMINAL:return
            self._finish(message.id,2,0,'exact action cancelled; ordinary stopping hold installed')
            self._stop()

    def _trajectory_command(self,message):
        with self.lock:
            if getattr(message,'_connection_header',{}).get('callerid','')!=GATEWAY:
                raise ValueError('controller command caller mismatch')
            if self.manual:raise ValueError('manual ownership blocks automatic controller command')
            # Validate before replacing any still-active proven curve.
            coordinate=GatedReferenceCoordinate.prepare(self,message) if message.points else None
            prepared=((coordinate,self.bus.now_ns+self.step_ns) if coordinate is not None
                else self._trajectory(message,controller_hold=True) if message.points else None)
            if self.active:self._finish(self.active,2,0,'gateway replaced action with controller hold')
            if prepared is None:self._stop()
            else:
                self.curve,self.curve_start=prepared
                self.curve_speed=dict(self.speed)
                if coordinate is not None:
                    self._event('original_gated_coordinate_hold',phase=coordinate.phase,
                        binding_id=coordinate.lease.model.binding_id,duration_sec=coordinate.duration,
                        message_sha256=__import__('hashlib').sha256(serialized(message)).hexdigest(),
                        retained_actuator_positions=coordinate.written.tolist(),
                        physical_velocity_audit=coordinate.velocity_audit)

    def _joint_command(self,message):
        from alicia_flexible_grasp.robot.endpoint_correction import sdk_counts
        from alicia_flexible_grasp.robot.observation_path_guard import segment_coefficients
        with self.lock:
            frame=message.header.frame_id;stamp=message.header.stamp.to_nsec()
            if (getattr(message,'_connection_header',{}).get('callerid','')!=GATEWAY or self.manual
                or frame not in ('motion_gateway','motion_gateway_reference_sync')
                or not self.epoch<=stamp<=self.bus.now_ns or not self.reference.legacy()):
                raise ValueError('direct command owner/frame/epoch/reference gate rejected')
            expected=ARM if frame=='motion_gateway_reference_sync' else ARM+('right_finger',)
            if tuple(message.name)!=expected or len(message.position)!=len(expected) or not np.isfinite(message.position).all():
                raise ValueError('direct command names/values invalid')
            if not np.array_equal(sdk_counts(message.position[:6]),sdk_counts(self.written[:6])):
                raise UnavailableBoundary('DIRECT_ARM_MOVEMENT_UNSUPPORTED_USE_PROVEN_TRAJECTORY')
            if frame=='motion_gateway_reference_sync':
                self._event('unchanged_reference_sync_requested');return
            gap=float(message.position[-1])
            if not 0.<=gap<=.05:raise ValueError('gripper command outside original 50mm limit')
            if gap==self.gripper_goal:
                self._event('unchanged_gripper_goal_retained',target_gap_m=gap);return
            current=float(self.targets[7]-self.targets[6])
            duration=float(self.parameters['/gripper/open_wait_sec' if gap>=current else '/gripper/simple_close_wait_sec'])
            if not 0.<duration<=10.:raise ValueError('bounded source gripper wait required')
            a=SimpleNamespace(positions=[current],velocities=[0.],accelerations=[0.])
            b=SimpleNamespace(positions=[gap],velocities=[0.],accelerations=[0.])
            self.gripper_curve=(segment_coefficients(a,b,duration,1),duration)
            self.gripper_start=self.bus.now_ns+self.step_ns;self.gripper_goal=gap
            self._event('actual_gripper_target_received',target_gap_m=gap,duration_sec=duration)

    def next_command(self,sim_time,real_steps):
        """Return bounded references; the caller alone owns the actual write."""
        from alicia_flexible_grasp.robot.observation_path_guard import _polynomial
        stamp=self.epoch+round(float(sim_time)*1e9)
        with self.lock:
            if stamp!=self.bus.now_ns or real_steps<self.last_observed_step:raise ValueError('physics/control owner time mismatch')
            if self.pending is not None:raise RuntimeError('previous actuator write was not committed')
            target=self.written.copy();velocity=np.zeros(8)
            coordinate=isinstance(self.curve,GatedReferenceCoordinate)
            elapsed=(stamp-self.curve_start)/1e9
            if coordinate:self.curve.check_step(self,elapsed)
            if self.curve is not None and stamp>=self.curve_start:
                q,v,a=sampled(self.curve,(stamp-self.curve_start)/1e9)
                self.desired=point(q,v,a)
                # Gated coordinate derivatives describe no actuator motion.
                # The retained physical curve was separately speed-certified.
                if not coordinate:velocity[:6]=v
            if self.gripper_curve is not None and stamp>=self.gripper_start:
                coefficients,duration=self.gripper_curve;gripper_elapsed=(stamp-self.gripper_start)/1e9
                if gripper_elapsed>=duration:gap=self.gripper_goal;gap_velocity=0.
                else:
                    gap=float(_polynomial(coefficients,gripper_elapsed/duration)[0])
                    gap_velocity=float(_polynomial(coefficients[:,1:]*np.arange(1,6),gripper_elapsed/duration)[0]/duration)
                target[-2:]=[-gap/2.,gap/2.];velocity[-2:]=[-gap_velocity/2.,gap_velocity/2.]
            eligible=self.last_control_sample<0 or stamp-self.last_control_sample>=self.command_period
            transmit=False;requested=self.requested_targets.copy();words=None
            if eligible:
                self.last_control_sample=stamp
                wire,mode=self.reference.map(self.desired.positions)
                if coordinate:self.curve.check_mapping(self,elapsed,wire)
                if wire is not None:target[:6]=wire
                else:velocity[:6]=0.
                requested=target.copy()
                self._validate_targets(requested)
                if self.driver.acquired:
                    # Admission consumes the original raw requested target.
                    # Hardware receives the codec-decoded value, never a raw
                    # continuous reference later relabelled as SDK evidence.
                    if not self.driver.admit_command(requested,stamp):
                        raise RuntimeError('ORIGINAL_ACTUATION_ADMISSION_REJECTED')
                    target,words=self.driver.quantize_command(requested)
                    changed=not np.array_equal(target,self.written)
                    transmit=bool(changed or self.last_transmit<0 or stamp-self.last_transmit>=self.keepalive_period)
                elif not np.array_equal(target,self.written):
                    raise RuntimeError('VIRTUAL_FEEDBACK_NOT_ACQUIRED')
            else:target=self.written.copy()
            if eligible and getattr(self,'reference_write_barrier_candidate',False):
                from .reference_write_barrier import optional_commit_barrier
                barrier=optional_commit_barrier(self,target,velocity)
                if barrier is not None:
                    if not self.reference_write_barrier_active:
                        self._event('reference_write_barrier_entered',**barrier)
                    self.reference_write_barrier_active=True
                    if transmit:
                        self.reference_write_barrier_suppressed+=1
                        transmit=False
                elif self.reference_write_barrier_active:
                    self._event('reference_write_barrier_left',retained_write_stamp_ns=self.write_stamp,
                        optional_commits_suppressed=self.reference_write_barrier_suppressed)
                    self.reference_write_barrier_active=False
            limits=self._current_speed()
            if any(abs(v)>limits[n]+1e-9 for n,v in zip(ARM,velocity[:6])):
                raise ValueError('continuous virtual controller velocity limit')
            self._validate_targets(target)
            # No actual actuator movement is admitted before the original
            # feedback/actuation acquisition is ready. Initialization hold is
            # separately permitted by the experiment reset boundary.
            self.targets=target;self.command_velocity=velocity
            self.requested_targets=requested
            self.pending=dict(target=target.copy(),stamp=stamp,step=int(real_steps)+1,
                requested=requested.copy(),sdk_words=words.copy() if words is not None else None,
                motion=bool(np.any(velocity[:6])),transmit=transmit)
            return target.copy()

    def commit_written(self,actual_targets,sim_time,real_steps):
        """Call only after the bounded actuator writer succeeded, before mj_step.

        real_steps is the number already completed; the committed command is
        bound to the next actual step. This method cannot claim that step ran.
        """
        stamp=self.epoch+round(float(sim_time)*1e9);actual=np.asarray(actual_targets,float)
        with self.lock:
            pending=self.pending
            if (pending is None or pending['stamp']!=stamp or pending['step']!=real_steps+1
                or actual.shape!=(8,) or not np.array_equal(actual,pending['target'])):
                raise ValueError('actual actuator write does not match issued command')
            suppress=False
            if getattr(self,'arm_write_barrier_candidate',False):
                if getattr(self,'arm_write_barrier',None) is None:raise RuntimeError('ARM write barrier candidate not installed')
                suppress=self.arm_write_barrier.suppress_commit(pending,actual)
                if suppress:self.arm_write_barrier_suppressed=getattr(self,'arm_write_barrier_suppressed',0)+1
            if self.driver.acquired and pending['transmit'] and not suppress:
                self.driver.commit_command(actual,stamp,real_steps+1,motion=pending['motion'])
                self.write_stamp=stamp
            if pending['transmit'] and not suppress:self.last_transmit=stamp
            self.written=actual.copy();self.write_step=real_steps+1;self.pending=None
            self.reference.environment(self.driver.acquired,self.write_stamp,actual,self.requested_targets,self.command_velocity)

    def observe_step(self,sim_time,real_steps):
        """Call after real mj_step and accepted feedback have been offered."""
        from control_msgs.msg import JointTrajectoryControllerState
        from actionlib_msgs.msg import GoalStatus,GoalStatusArray
        stamp=self.epoch+round(float(sim_time)*1e9)
        with self.lock:
            if stamp!=self.bus.now_ns or real_steps!=self.write_step or real_steps<=self.last_observed_step:
                raise ValueError('execution observation requires the committed actual next mj_step')
            self.last_observed_step=real_steps
            if self.reference.tick():
                if self.active:self._finish(self.active,4,-1,'original physical reference fault requested retained SDK hold')
                self.curve=None;self.desired=point(self.written[:6]);self.command_velocity[:6]=0.
            feedback=self.last_feedback
            measured_velocity=self.last_feedback_velocity
            if (feedback is not None and self.last_feedback_physical_step is not None
                    and self.last_feedback_physical_step>real_steps):
                raise ValueError('physical velocity observation is ahead of actual mj_step')
            if feedback is not None and stamp-self.last_state_pub>=self.state_period:
                state=JointTrajectoryControllerState();state.header.stamp=self.bus.rospy.Time.now();state.joint_names=list(ARM)
                state.desired=deepcopy(self.desired)
                state.actual=point(feedback.position[:6],measured_velocity[:6],[])
                state.error=point(np.array(state.desired.positions)-np.array(state.actual.positions),
                    np.array(state.desired.velocities)-np.array(state.actual.velocities),[])
                self.state_pub.publish(state);self.last_state_pub=stamp
                hand=JointTrajectoryControllerState();hand.header=deepcopy(state.header);hand.joint_names=['right_finger']
                hand.desired=point([self.requested_targets[7]-self.requested_targets[6]],
                    [self.command_velocity[7]-self.command_velocity[6]],[0.])
                hand.actual=point([feedback.position[-1]],[measured_velocity[-1]],[])
                hand.error=point([hand.desired.positions[0]-hand.actual.positions[0]],
                    [hand.desired.velocities[0]-hand.actual.velocities[0]],[]);self.hand_state_pub.publish(hand)
            if self.active and feedback is not None:
                record=self.goals[self.active];path,goal,velocity,grace=record['tolerances']
                age=(stamp-feedback.header.stamp.to_nsec())/1e9
                error=np.abs(np.asarray(self.desired.positions)-np.asarray(feedback.position[:6]))
                speed_error=np.abs(np.asarray(self.desired.velocities)-measured_velocity[:6])
                if age<0 or age>float(self.parameters.get('/robot/strict_execution_controller_sync_max_feedback_age_sec',.5)):
                    self._finish(self.active,4,-4,'accepted measured state stale or future')
                elif record['start_ns']<=stamp<record['end_ns'] and np.any(error>path):
                    self._finish(self.active,4,-4,'actual path tolerance violated')
                elif stamp>=record['end_ns'] and feedback.header.stamp.to_nsec()>=record['end_ns']:
                    if np.all(error<=goal) and np.all(speed_error<=velocity):
                        self._finish(self.active,3,0,'actual measured endpoint and stopped velocity passed')
                    elif stamp>=record['end_ns']+round(grace*1e9):
                        self._finish(self.active,4,-5,'actual goal tolerance deadline exceeded')
            if stamp-self.last_action_pub>=self.status_period:
                status=GoalStatusArray();status.header.stamp=self.bus.rospy.Time.now()
                # Original observers need every pending ID; terminal history is
                # retained for this bounded trial, never dropped to admit work.
                status.status_list=[GoalStatus(goal_id=deepcopy(r['envelope'].goal_id),status=r['state']) for r in self.goals.values()]
                self.status_pub.publish(status);self.last_action_pub=stamp
            self.condition.notify_all()

    def execute(self,plan,wait=True):
        from control_msgs.msg import FollowJointTrajectoryAction,FollowJointTrajectoryGoal
        client=LocalActionClient(self,ACTION,FollowJointTrajectoryAction)
        goal=FollowJointTrajectoryGoal();goal.trajectory=deepcopy(plan.joint_trajectory)
        client.send_goal(goal)
        if not wait:return True  # submitted, exactly the MoveIt nonblocking convention
        if not client.wait_for_result():return False
        result=client.get_result();return client.get_state()==3 and result is not None and result.error_code==0

    def stop(self):
        with self.lock:
            if self.active:self._finish(self.active,2,0,'MoveIt stop requested ordinary local stopping hold')
            self._stop()

    def status(self):
        with self.lock:return dict(backend='real_mj_step_bounded_reference_transport',active_goal=self.active,
            action_goals=len(self.goals),successful_trajectory_goals=sum(r['state']==3 for r in self.goals.values()),
            measured_physics_steps=self.last_observed_step,physical_reference_services=True,
            reference_write_barrier_candidate=getattr(self,'reference_write_barrier_candidate',False),
            optional_same_word_commits_suppressed=getattr(self,'reference_write_barrier_suppressed',0),
            arm_write_barrier_candidate=getattr(self,'arm_write_barrier_candidate',False),
            arm_optional_commits_suppressed=getattr(self,'arm_write_barrier_suppressed',0),
            complete_task_ready=False,grasp_success=None,hardware_connected=False)

    def close(self,*,restore=False):
        with self.lock:
            if self.closed:return
            self.closed=True
            if self.active:self._finish(self.active,2,0,'isolated physics stopped; trajectory incomplete')
            self.condition.notify_all()
            write_new(self.output/'results.json',dict(status=self.status(),actions=[dict(goal_id=k,state=v['state'],
                error_code=getattr(v['result'],'error_code',None),message=getattr(v['result'],'error_string',None))
                for k,v in self.goals.items()],complete_task_trials=0,success=None))
            self.reference.close();self.events.close()
            if restore:
                import actionlib
                actionlib.SimpleActionClient=self.saved_action_client
