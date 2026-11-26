"""Use the existing same-word manual recovery transaction before one new grasp."""
import hashlib
import json
from pathlib import Path
import sys
import time

import rospy
import rosgraph
from std_msgs.msg import Bool, Header
from sensor_msgs.msg import JointState
from actionlib_msgs.msg import GoalStatusArray
from std_srvs.srv import Trigger
from alicia_d_driver.msg import PhysicalReferenceState
from alicia_flexible_grasp_supervisor.msg import GraspState

stage=Path(__file__).resolve().parent
plan=json.loads((stage/'plan.json').read_bytes())
work=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0,str(work/'tools'))
from experiment_storage import select
store=select('ssd',config_path=work/'.runtime/experiment_storage.json')
out=store.maintenance_root/plan['run_id']
identity=store.validate(out)
assert identity['filesystem_uuid']=='32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
assert out.is_dir() and not (out/'manual_cleanup.json').exists() and not (out/'authorization.json').exists()
plan['out']=str(out)
(stage/'plan.json').write_text(json.dumps(plan,ensure_ascii=False,indent=2)+'\n')
rospy.init_node('grasp_manual_reference_recovery',anonymous=True,disable_rosout=True)
master=rosgraph.Master(rospy.get_name())
service='/supervisor/cleanup_physical_reference_manual'
servers=dict(master.getSystemState()[2])
assert servers.get(service)==['/motion_gateway']
state=rospy.wait_for_message('/grasp/state',GraspState,timeout=3)
assert state.active is False and state._connection_header['callerid']=='/grasp_task_node'
for topic in ('/alicia_controller/follow_joint_trajectory/status','/hand_controller/follow_joint_trajectory/status'):
    status=rospy.wait_for_message(topic,GoalStatusArray,timeout=3)
    assert not any(g.status in (0,1,6,7) for g in status.status_list)
# Recover the normal GUI ownership handshake before the manual-only transaction.
if master.getParam('/gui/joint_direct_mode') is False:
    acknowledgements=[]
    def receive(message):
        if message._connection_header.get('callerid')=='/alicia_supervisor_gui':
            acknowledgements.append((rospy.Time.now().to_nsec(),bool(message.data),
                                     message._connection_header.get('latching')))
    sub=rospy.Subscriber('/gui/joint_direct_mode',Bool,receive,queue_size=4)
    pub=rospy.Publisher('/gui/joint_direct_mode',Bool,queue_size=1,latch=True)
    try:
        end=time.monotonic()+3
        while pub.get_num_connections()==0 and time.monotonic()<end:
            time.sleep(.025)
        assert pub.get_num_connections()>0
        fresh=rospy.wait_for_message('/alicia_d/accepted_joint_states',JointState,timeout=3)
        request_ns=rospy.Time.now().to_nsec()
        assert 0<=request_ns-fresh.header.stamp.to_nsec()<200_000_000
        rospy.set_param('/gui/joint_direct_mode',True)
        pub.publish(Bool(data=True))
        end=time.monotonic()+4
        while time.monotonic()<end and not any(ns>=request_ns and yes and latch=='1'
                                               for ns,yes,latch in acknowledgements):
            time.sleep(.025)
        assert any(ns>=request_ns and yes and latch=='1' for ns,yes,latch in acknowledgements)
        with (out/'manual_handoff.json').open('x') as f:
            json.dump(dict(requested_ns=request_ns,actual_gui_ack_received=True,
                           purpose='recover prior failed control reference'),f,indent=2)
    finally:
        sub.unregister()
        pub.unregister()
manual=rospy.wait_for_message('/gui/joint_direct_mode',Bool,timeout=3)
assert manual.data is True and manual._connection_header['callerid']=='/alicia_supervisor_gui'
assert master.getParam('/gui/joint_direct_mode') is True
epoch=rospy.wait_for_message('/alicia_d/control_reference_epoch',Header,timeout=3)
before=rospy.wait_for_message('/alicia_d/accepted_joint_states',JointState,timeout=3)
assert before.header.frame_id=='sdk_measured'
driver=rospy.wait_for_message('/alicia_d/physical_reference_state',PhysicalReferenceState,timeout=3)
hardware=rospy.wait_for_message('/bessica_d_hw_interface/physical_reference_state',PhysicalReferenceState,timeout=3)
assert driver.phase==7 and hardware.phase==7
authorization=dict(source='actual_user_message',text=plan['text'],authorized_attempts=1,storage=identity,
    prerequisite='existing manual same-word reference cleanup after the previous failed episode',
    manual_owner_confirmed=True,task_inactive=True,controller_actions_idle=True,
    epoch_ns=epoch.stamp.to_nsec(),driver_phase=driver.phase,hardware_phase=hardware.phase,
    reference_cleanup_service_owner='/motion_gateway')
with (out/'authorization.json').open('x') as f:
    json.dump(authorization,f,ensure_ascii=False,indent=2)
result=dict(service=service,called_ns=time.time_ns())
try:
    response=rospy.ServiceProxy(service,Trigger)()
    result.update(success=response.success,message=json.loads(response.message))
    with (out/'manual_cleanup.json').open('x') as f:
        json.dump(result,f,ensure_ascii=False,indent=2)
    assert response.success,response.message
    assert result['message']['code'] in ('PHYSICAL_MANUAL_CLEANUP_COMPLETE','PHYSICAL_MANUAL_CLEANUP_ALREADY_CLEAR')
    assert result['message']['motion_submitted'] is False
    assert result['message']['automatic_owner_restored'] is False
    after_epoch=rospy.wait_for_message('/alicia_d/control_reference_epoch',Header,timeout=3)
    after=rospy.wait_for_message('/alicia_d/accepted_joint_states',JointState,timeout=3)
    assert after_epoch.stamp==epoch.stamp
    qb=dict(zip(before.name,before.position));qa=dict(zip(after.name,after.position))
    assert max(abs(qa[n]-qb[n]) for n in qb if n.startswith('Joint'))<=.004
    assert master.getParam('/gui/joint_direct_mode') is True
    result.update(accepted_epoch_unchanged=True,actual_joint_span_within_original_stationary_gate=True,
                  manual_owner_retained=True)
    with (out/'manual_cleanup_verified.json').open('x') as f:
        json.dump(result,f,ensure_ascii=False,indent=2)
except BaseException as exc:
    with (out/'manual_cleanup_failure.json').open('x') as f:
        json.dump(dict(result=result,error=repr(exc)),f,ensure_ascii=False,indent=2)
    raise
print(out)
print('Manual reference recovery verified',result['message']['code'],flush=True)
