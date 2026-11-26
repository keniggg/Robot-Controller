"""Process-local MoveIt commander/services over actual native planning code.

Production MoveItPlanner and task/gateway classes remain unchanged. Execution
is unavailable unless an explicit isolated physical transport is bound.
"""
from copy import deepcopy
import json
import math
from pathlib import Path
import threading
import numpy as np

from .native_moveit import NativeMoveIt
from .transport import UnavailableBoundary

ARM=['Joint%d'%i for i in range(1,7)]


def matrix(pose):
    from tf.transformations import quaternion_matrix
    if hasattr(pose,'header') and pose.header.frame_id not in ('','base_link'):
        raise ValueError('explicit base_link pose required')
    p=getattr(pose,'pose',pose);q=p.orientation
    t=quaternion_matrix([q.x,q.y,q.z,q.w]);t[:3,3]=[p.position.x,p.position.y,p.position.z]
    return t.reshape(-1).tolist()


def pose_from(values,stamp):
    from geometry_msgs.msg import PoseStamped
    from tf.transformations import quaternion_from_matrix
    a=np.asarray(values).reshape(4,4);p=PoseStamped();p.header.frame_id='base_link';p.header.stamp=stamp
    p.pose.position.x,p.pose.position.y,p.pose.position.z=map(float,a[:3,3])
    p.pose.orientation.x,p.pose.orientation.y,p.pose.orientation.z,p.pose.orientation.w=map(float,quaternion_from_matrix(a))
    return p


def trajectory(result,bus):
    from moveit_msgs.msg import RobotTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    t=RobotTrajectory();t.joint_trajectory.joint_names=result.get('joint_names',[])
    t.joint_trajectory.header.frame_id='base_link'
    for row in result.get('points',[]):
        p=JointTrajectoryPoint();p.positions=row['positions'];p.velocities=row['velocities'];p.accelerations=row['accelerations']
        p.time_from_start=bus.rospy.Duration.from_sec(row['time_from_start_sec']);t.joint_trajectory.points.append(p)
    return t


class NativeCommander:
    def __init__(self,bus,build,parameters,output,seed):
        self.bus=bus;self.native=NativeMoveIt(build,parameters,output,seed);self.feedback=None
        self.lock=threading.RLock();self.restore=[];self.execution_rejections=[];self.execution=None
        from sensor_msgs.msg import JointState
        from moveit_msgs.srv import GetPositionIK,GetPositionFK,GetCartesianPath,GetPlanningScene,GetStateValidity
        with bus.node('/isolated_native_moveit'):
            bus.subscriber('/alicia_d/accepted_joint_states',JointState,self.on_feedback)
            for name,kind,callback in [('/compute_ik',GetPositionIK,self.ik),('/compute_fk',GetPositionFK,self.fk),
                    ('/compute_cartesian_path',GetCartesianPath,self.cartesian),('/get_planning_scene',GetPlanningScene,self.scene),
                    ('/check_state_validity',GetStateValidity,self.validity)]:
                bus.rospy.Service(name,kind,callback)
        import moveit_commander
        for name,value in [('roscpp_initialize',lambda argv:None),('roscpp_shutdown',lambda:None),
            ('RobotCommander',lambda *a,**kw:self),('PlanningSceneInterface',lambda *a,**kw:self),
            ('MoveGroupCommander',lambda name,*a,**kw:Group(self,name))]:
            self.restore.append((moveit_commander,name,getattr(moveit_commander,name)));setattr(moveit_commander,name,value)

    def on_feedback(self,msg):
        with self.lock:self.feedback=deepcopy(msg)

    def get_current_state(self):
        from moveit_msgs.msg import RobotState
        with self.lock:
            if self.feedback is None:raise RuntimeError('no actual accepted virtual feedback')
            r=RobotState();r.joint_state=deepcopy(self.feedback);return r

    def query(self,operation,state=None,**fields):
        r=state if state is not None else self.get_current_state()
        if r.attached_collision_objects:raise UnavailableBoundary('NATIVE_ATTACHED_BODY_ADAPTER_NOT_IMPLEMENTED')
        pos=dict(zip(r.joint_state.name,r.joint_state.position));gap=float(pos['right_finger'])
        # Existing driver wire right_finger means full gap. The A URDF joint
        # denotes one finger displacement. No model/limit change occurs here.
        if not 0<=gap<=.05:raise ValueError('public measured aperture outside 50mm')
        return self.native.query(dict(operation=operation,start=[pos[n] for n in ARM],
            right_finger_position_m=gap/2,objects=[],**fields))

    def ik(self,req):
        from moveit_msgs.srv import GetPositionIKResponse
        r=GetPositionIKResponse();v=req.ik_request
        if v.group_name!='alicia' or v.ik_link_name not in ('','tool0') or not v.avoid_collisions:
            raise ValueError('unsupported IK contract')
        result=self.query('ik',v.robot_state,target=matrix(v.pose_stamped),timeout_sec=v.timeout.to_sec())
        r.error_code.val=1 if result['solved'] else -31
        if result['solved']:
            r.solution=deepcopy(v.robot_state);mapping=dict(zip(ARM,result['solution']))
            r.solution.joint_state.position=[mapping.get(n,x) for n,x in zip(r.solution.joint_state.name,r.solution.joint_state.position)]
        return r

    def fk(self,req):
        from moveit_msgs.srv import GetPositionFKResponse
        if list(req.fk_link_names)!=['tool0'] or req.header.frame_id not in ('','base_link'):raise ValueError('unsupported FK frame')
        result=self.query('check',req.robot_state);r=GetPositionFKResponse();r.error_code.val=1
        r.fk_link_names=['tool0'];r.pose_stamped=[pose_from(result['tool0_transform'],req.robot_state.joint_state.header.stamp)];return r

    def cartesian(self,req):
        from moveit_msgs.srv import GetCartesianPathResponse
        if req.group_name!='alicia' or req.link_name not in ('','tool0') or not req.avoid_collisions:
            raise ValueError('unsupported Cartesian contract')
        if req.header.frame_id not in ('','base_link'):raise ValueError('unsupported Cartesian frame')
        result=self.query('cartesian',req.start_state,waypoints=[matrix(p) for p in req.waypoints],
            eef_step_m=req.max_step,jump_threshold=req.jump_threshold,velocity_scaling=.2,acceleration_scaling=.3)
        r=GetCartesianPathResponse();r.start_state=deepcopy(req.start_state);r.fraction=result['fraction']
        r.solution=trajectory(result,self.bus);r.error_code.val=1 if result['fraction']>0 else -1;return r

    def scene(self,req):
        from moveit_msgs.srv import GetPlanningSceneResponse
        from moveit_msgs.msg import PlanningScene,PlanningSceneComponents
        mask=int(req.components.components)
        result=self.query('scene',scene_components=mask)
        scene=PlanningScene();scene.deserialize(bytes.fromhex(result['scene_wire_hex']))
        # Honor the actual native MoveIt component semantics. ATTACHED_OBJECTS
        # in 1.1.16 also returns joint positions; retain those unchanged. Do
        # not inject live feedback timestamps into an attachment-only query.
        if mask & PlanningSceneComponents.ROBOT_STATE:
            scene.robot_state.joint_state=self.get_current_state().joint_state
        return GetPlanningSceneResponse(scene)

    def validity(self,req):
        from moveit_msgs.srv import GetStateValidityResponse
        if req.constraints.name or req.constraints.joint_constraints or req.constraints.position_constraints or req.constraints.orientation_constraints:
            raise UnavailableBoundary('NATIVE_EXTRA_CONSTRAINT_ADAPTER_NOT_IMPLEMENTED')
        r=GetStateValidityResponse();r.valid=self.query('check',req.robot_state)['valid'];return r

    def bind_execution(self,execution):
        if self.execution is not None or execution.bus is not self.bus:
            raise ValueError('execution must bind once to the same isolated transport')
        self.execution=execution

    def execute(self,plan,wait=True):
        if self.execution is not None:return self.execution.execute(plan,wait=wait)
        self.execution_rejections.append(dict(stamp_ns=self.bus.now_ns,points=len(plan.joint_trajectory.points)))
        raise UnavailableBoundary('VIRTUAL_TRAJECTORY_CONTROLLER_NOT_IMPLEMENTED')

    def close(self, *, restore=True):
        self.native.close()
        if restore:
            for owner,name,value in reversed(self.restore):setattr(owner,name,value)


class Group:
    def __init__(self,owner,name):
        if name not in ('alicia','hand'):raise ValueError('unsupported group')
        self.owner=owner;self.name=name;self.start=None;self.target=None;self.kind=None
        self.velocity=.3;self.acceleration=.5;self.planning_time=2.;self.attempts=1
        self.joint_tolerance=.0001;self.position_tolerance=.0001;self.orientation_tolerance=.001
    def set_max_velocity_scaling_factor(self,v):self.velocity=float(v)
    def set_max_acceleration_scaling_factor(self,v):self.acceleration=float(v)
    def set_planning_time(self,v):self.planning_time=float(v)
    def get_planning_time(self):return self.planning_time
    def set_num_planning_attempts(self,v):self.attempts=int(v)
    def get_active_joints(self):return ARM if self.name=='alicia' else ['right_finger']
    def get_planning_frame(self):return 'base_link'
    def get_end_effector_link(self):return 'tool0'
    def set_start_state(self,state):self.start=deepcopy(state)
    def set_start_state_to_current_state(self):self.start=None
    def get_goal_joint_tolerance(self):return self.joint_tolerance
    def set_goal_joint_tolerance(self,v):self.joint_tolerance=float(v)
    def get_goal_position_tolerance(self):return self.position_tolerance
    def get_goal_orientation_tolerance(self):return self.orientation_tolerance
    def clear_pose_targets(self):self.target=None;self.kind=None
    def get_current_joint_values(self):
        r=self.owner.get_current_state().joint_state;p=dict(zip(r.name,r.position));return [p[n] for n in self.get_active_joints()]
    def get_current_pose(self):
        state=self.owner.get_current_state();result=self.owner.query('check',state)
        return pose_from(result['tool0_transform'],state.joint_state.header.stamp)
    def set_pose_target(self,p):self.target=matrix(p);self.kind='target'
    def set_position_target(self,p):raise RuntimeError('unconstrained position-only planning unavailable')
    def set_joint_value_target(self,value):
        if self.name!='alicia':raise UnavailableBoundary('VIRTUAL_GRIPPER_COMMAND_NOT_IMPLEMENTED')
        self.target=[value[n] for n in ARM] if isinstance(value,dict) else list(value);self.kind='goal'
    def plan(self):
        from moveit_msgs.msg import MoveItErrorCodes
        if self.name!='alicia' or not self.kind:raise ValueError('no arm planning target')
        if not math.isfinite(self.planning_time) or self.planning_time<=0:raise ValueError('invalid requested planning budget')
        # A sequence can pass its 30s remaining deadline as a per-call upper
        # bound. Respect both it and this experiment's stricter 5s solver cap.
        result=self.owner.query('plan',self.start,**{self.kind:self.target},planning_time_sec=min(5.,self.planning_time),
            planning_time_requested_sec=self.planning_time,
            ik_timeout_sec=.2,velocity_scaling=self.velocity,acceleration_scaling=self.acceleration)
        code=MoveItErrorCodes();code.val=1 if result['solved'] else -1
        return result['solved'],trajectory(result,self.owner.bus),result['wall_sec'],code
    def retime_trajectory(self,state,plan,velocity_scaling_factor=1.,acceleration_scaling_factor=1.,algorithm='iterative_time_parameterization'):
        if algorithm!='iterative_time_parameterization':raise ValueError('unsupported retiming algorithm')
        result=self.owner.query('retime',state,path=[list(p.positions) for p in plan.joint_trajectory.points],
            velocity_scaling=velocity_scaling_factor,acceleration_scaling=acceleration_scaling_factor)
        return trajectory(result,self.owner.bus)
    def execute(self,plan,wait=True):return self.owner.execute(plan,wait=wait)
    def stop(self):
        if self.owner.execution is not None:self.owner.execution.stop()
    def go(self,wait=True):
        ok,plan,_,_=self.plan();return self.execute(plan,wait) if ok else False
