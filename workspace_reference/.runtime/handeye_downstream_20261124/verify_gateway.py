"""Reload only the idle ROS planning gateway and exercise its plan-only endpoint."""
import hashlib
import json
import os
from pathlib import Path
import socket
import sys
import time
import xmlrpc.client

import numpy as np
import rosgraph
import rospy
from actionlib_msgs.msg import GoalStatusArray
from alicia_flexible_grasp_supervisor.msg import GraspState
from alicia_flexible_grasp_supervisor.srv import SetTargetPose, SetTargetPoseRequest
from std_msgs.msg import Bool
from tf.transformations import quaternion_from_matrix

root = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
out = root / 'handeye_downstream_repair_20261124_a01'
audit = root / 'handeye_pair_grasp_20261124T062039.820252Z_eb643972795f48b19e40b03fa7f4e8b4' / 'observation_request_208_audit.json'
model_sha = '636caf20c904a121d97e87914997f7329629b887a3b3a0ac649a369498e3c342'
caller = '/handeye_downstream_plan_only'
gateway = '/motion_gateway'
others = ['/alicia_d_driver_node','/bessica_d_hw_interface','/move_group','/supervisor_camera','/grasp_task_node']
actions = ['/alicia_controller/follow_joint_trajectory/status','/hand_controller/follow_joint_trajectory/status',
           '/execute_trajectory/status','/move_group/status']
assert sys.argv[1:] == ['--reload-and-check']
master = rosgraph.Master(caller)
socket.setdefaulttimeout(4)
report = {'archived_request':208,'execute':False,'service':'/supervisor/check_observation_pose_strict',
          'robot_description_sha256':model_sha,'rows':[]}

def pid(uri):
    code, _, value = xmlrpc.client.ServerProxy(uri).getPid(caller)
    assert code == 1
    return int(value)

def ids():
    return {n:pid(master.lookupNode(n)) for n in [gateway]+others}

def idle():
    assert master.getParam('/gui/joint_direct_mode') is True
    assert rospy.wait_for_message('/gui/joint_direct_mode',Bool,timeout=4).data
    state = rospy.wait_for_message('/grasp/state',GraspState,timeout=4)
    assert not state.active, (state.state,state.active)
    feedback={}
    for topic in actions:
        sample=rospy.wait_for_message(topic,GoalStatusArray,timeout=4)
        age=(rospy.Time.now()-sample.header.stamp).to_sec()
        statuses=[v.status for v in sample.status_list]
        assert 0 <= age < 3 and all(s in (2,3,4,5,8,9) for s in statuses), (topic,age,statuses)
        feedback[topic]=statuses
    assert master.getParam('/gui/joint_direct_mode') is True
    return {'state':state.state,'active':state.active,'manual':True,'goal_statuses':feedback}

def verify_files():
    conf=json.loads((out/'before.json').read_text())
    for name, val in conf['file_bindings'].items():
        assert hashlib.sha256(Path(name).read_bytes()).hexdigest()==val['candidate_sha256'],name
    assert hashlib.sha256(master.getParam('/robot_description').encode()).hexdigest()==model_sha

def run():
    verify_files()
    report['before']=before=ids()
    old=before[gateway]
    assert old==609213
    uri=master.lookupNode(gateway)
    ppid=Path('/proc',str(old),'stat').read_text().rsplit(')',1)[1].split()[1]
    parent=Path('/proc',ppid,'cmdline').read_bytes().split(b'\0')
    assert b'.runtime/full_latest_gen36_single_observation_20261016.launch' in parent
    report['before_idle']=idle()
    assert ids()==before and pid(uri)==old
    report['shutdown_ack']=xmlrpc.client.ServerProxy(uri).shutdown(caller,'reload verified planning-only reach classifier while idle')
    assert report['shutdown_ack'][0]==1
    until=time.monotonic()+25
    while time.monotonic()<until:
        try:
            newpid=pid(master.lookupNode(gateway))
        except (OSError,rosgraph.MasterError,xmlrpc.client.Error):
            newpid=old
        if newpid!=old: break
        time.sleep(.25)
    assert newpid!=old, 'existing roslaunch did not respawn gateway'
    rospy.wait_for_service(report['service'],timeout=15)
    report['after']=after=ids()
    assert all(before[n]==after[n] for n in others) and after[gateway]==newpid
    report['after_idle']=idle()
    verify_files()
    candidates=json.loads(audit.read_text())['observation_failure_diagnostics']['observation_candidates']
    service=rospy.ServiceProxy(report['service'],SetTargetPose)
    assert len(candidates)==70
    for c in candidates:
        assert not rospy.is_shutdown() and master.getParam('/gui/joint_direct_mode') is True
        r=SetTargetPoseRequest()
        assert c['frame_id']=='base_link'
        r.execute=False
        r.target.header.frame_id='base_link'
        r.target.header.stamp=rospy.Time.now()
        mat=np.array(c['base_from_tool'])
        pose=r.target.pose
        pose.position.x,pose.position.y,pose.position.z=map(float,mat[:3,3])
        pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w=map(float,quaternion_from_matrix(mat))
        t=time.monotonic_ns()
        answer=service(r)
        sec=(time.monotonic_ns()-t)/1.e9
        report['rows'].append(dict(candidate=c['candidate_index'],success=answer.success,diagnostic=answer.message,wall_seconds=sec))
        assert not answer.success and 'OBSERVATION_MODEL_REACH_EXCLUDED' in answer.message and model_sha in answer.message, answer.message
    report['final_idle']=idle()
    assert ids()==after
    report['all_verified']=True

if __name__=='__main__':
    with (out/'live_gateway.json').open('x') as record:
        try:
            os.environ['ROS_LOG_DIR']=str(out/'ros')
            rospy.init_node(caller[1:],anonymous=True,disable_signals=True)
            run()
        except BaseException as exc:
            report['error']=repr(exc)
            raise
        finally:
            json.dump(report,record,indent=2,ensure_ascii=False)
            print({key:report.get(key) for key in ['before','after','all_verified','error']},'responses',len(report['rows']),flush=True)
