"""Plan-only positive control derived from one measured posture. No motion client."""
import hashlib
import json
import math
import os
from pathlib import Path
import time

import rospy
from sensor_msgs.msg import JointState
from moveit_msgs.srv import GetPositionFK, GetPositionFKRequest
from alicia_flexible_grasp_supervisor.msg import GraspState
from alicia_flexible_grasp_supervisor.srv import SetTargetPose, SetTargetPoseRequest

out = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/handeye_downstream_repair_20261124_a01')
os.environ['ROS_LOG_DIR']=str(out/'ros')
with (out/'reachable_control.json').open('x') as stream:
    data={'execute':False,'purpose':'positive control using an FK-generated target, no object/visibility claims'}
    try:
        rospy.init_node('downstream_reachable_control',anonymous=True,disable_signals=True)
        assert rospy.get_param('/gui/joint_direct_mode') is True
        assert not rospy.wait_for_message('/grasp/state',GraspState,timeout=4).active
        digest=hashlib.sha256(rospy.get_param('/robot_description').encode()).hexdigest()
        assert digest==json.loads((out/'live_gateway.json').read_text())['robot_description_sha256']
        feedback=rospy.wait_for_message('/joint_states',JointState,timeout=4)
        assert 0<=(rospy.Time.now()-feedback.header.stamp).to_sec()<1.
        q=list(feedback.position)
        names=list(feedback.name)
        assert all('Joint%d'%n in names for n in range(1,7))
        wrist=names.index('Joint5')
        delta=-math.copysign(math.radians(1.),q[wrist] or 1.)
        q[wrist]+=delta
        req=GetPositionFKRequest()
        req.header.frame_id='base_link'
        req.fk_link_names=['tool0']
        req.robot_state.is_diff=True
        req.robot_state.joint_state.name=names
        req.robot_state.joint_state.position=q
        fk=rospy.ServiceProxy('/compute_fk',GetPositionFK)(req)
        assert fk.error_code.val==1 and fk.fk_link_names==['tool0']
        r=SetTargetPoseRequest()
        r.execute=False
        r.target=fk.pose_stamped[0]
        assert r.target.header.frame_id=='base_link'
        r.target.header.stamp=rospy.Time.now()
        assert rospy.get_param('/gui/joint_direct_mode') is True
        start=time.monotonic_ns()
        response=rospy.ServiceProxy('/supervisor/check_observation_pose_strict',SetTargetPose)(r)
        data.update(model_sha256=digest,measured_stamp_ns=feedback.header.stamp.to_nsec(),
                    joint_names=names,measured_positions=list(feedback.position),fk_positions=q,
                    synthetic_joint5_offset_rad=delta,elapsed_sec=(time.monotonic_ns()-start)/1e9,
                    planned=response.success,message=response.message)
        data['manual_after']=rospy.get_param('/gui/joint_direct_mode')
        data['grasp_active_after']=rospy.wait_for_message('/grasp/state',GraspState,timeout=4).active
        assert data['manual_after'] is True and not data['grasp_active_after']
    finally:
        json.dump(data,stream,indent=2,ensure_ascii=False)
        print(data.get('planned'),data.get('message'),data.get('elapsed_sec'))
