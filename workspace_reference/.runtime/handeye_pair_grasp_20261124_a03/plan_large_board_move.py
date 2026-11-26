"""Query MoveIt's plan-only service and record the returned trajectory."""
import hashlib
import io
import json
import math
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import rospy
from alicia_flexible_grasp_supervisor.msg import GraspState
from moveit_msgs.msg import Constraints, JointConstraint
from moveit_msgs.srv import GetMotionPlan, GetMotionPlanRequest
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool


station, source, out = (Path(p) for p in sys.argv[1:])
root = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
assert out.resolve().parent == station.resolve().parent == root
assert subprocess.check_output(['findmnt','-n','-T',str(out.parent),'-o','UUID']).decode().strip()=='32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
out.mkdir()
os.environ['ROS_LOG_DIR'] = str(out/'ros')
model_expected = '636caf20c904a121d97e87914997f7329629b887a3b3a0ac649a369498e3c342'
names = tuple(f'Joint{index}' for index in range(1,7))
model_input = source.read_bytes()
data = json.loads(model_input)
goals = {'fixed_board_near_fault': data['end_q_deg'] if 'end_q_deg' in data else data['terminal']['q_deg']}
assert len(goals['fixed_board_near_fault']) == 6
start = json.loads(next(station.glob('*_post_hold_geometry.json')).read_text())
ref = np.asarray(start['accepted_positions_rad'][:6])
log = {'goals_deg':goals, 'starting_station':str(station),'goal_source':str(source),
       'goal_source_sha256':hashlib.sha256(model_input).hexdigest(),'queries':[],
       'scope':'GetMotionPlan only, never sent to a controller'}
try:
    rospy.init_node('fixed_board_large_move_plan_only',anonymous=True,disable_signals=True)
    assert rospy.get_param('/gui/joint_direct_mode') is True
    assert rospy.wait_for_message('/gui/joint_direct_mode',Bool,timeout=4.).data is True
    assert not rospy.wait_for_message('/grasp/state',GraspState,timeout=4.).active
    desc = rospy.get_param('/robot_description')
    log['active_model_sha256'] = hashlib.sha256(desc.encode()).hexdigest()
    assert log['active_model_sha256'] == model_expected
    accepted = rospy.wait_for_message('/alicia_d/accepted_joint_states',JointState,timeout=4.)
    q = np.array([accepted.position[accepted.name.index(n)] for n in names])
    assert 0<=(rospy.Time.now()-accepted.header.stamp).to_sec()<.3
    assert np.max(np.abs(q-ref))<=np.radians(.15)
    log['state_stamp_ns'] = accepted.header.stamp.to_nsec()
    log['sample_deg'] = np.degrees(q).tolist()
    path = '/plan_kinematic_path'
    rospy.wait_for_service(path,timeout=4.)
    request_plan = rospy.ServiceProxy(path,GetMotionPlan)
    for label, goal in goals.items():
        request = GetMotionPlanRequest()
        s = request.motion_plan_request
        s.group_name = 'alicia'
        s.start_state.is_diff = True
        s.start_state.joint_state = accepted
        s.num_planning_attempts = 2
        s.allowed_planning_time = 3.
        s.max_velocity_scaling_factor = .10
        s.max_acceleration_scaling_factor = .10
        constraints = Constraints(name=label)
        constraints.joint_constraints = [
            JointConstraint(joint_name=n,position=math.radians(p),tolerance_above=.001,
                            tolerance_below=.001,weight=1.)
            for n,p in zip(names,goal)]
        s.goal_constraints = [constraints]
        result = request_plan(request).motion_plan_response
        trajectory = result.trajectory.joint_trajectory
        wire = io.BytesIO()
        result.trajectory.serialize(wire)
        (out/(label+'.rosmsg')).write_bytes(wire.getvalue())
        log['queries'].append(dict(label=label,code=result.error_code.val,
            planning_seconds=result.planning_time,
            trajectory_sha256=hashlib.sha256(wire.getvalue()).hexdigest(),
            joint_names=list(trajectory.joint_names),
            points=[dict(t_ns=p.time_from_start.to_nsec(),positions=list(p.positions),
                         velocities=list(p.velocities),accelerations=list(p.accelerations))
                    for p in trajectory.points]))
finally:
    (out/'plan.json').write_text(json.dumps(log,indent=2)+'\n')
print(out,[(q['code'],len(q['points'])) for q in log['queries']],flush=True)
