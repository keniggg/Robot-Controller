"""Observe one original same-word recovery; never submit a grasp or raw command."""
import json
from pathlib import Path
import threading
import time
import sys

import rosgraph
import rospy
from actionlib_msgs.msg import GoalStatusArray
from control_msgs.msg import JointTrajectoryControllerState
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Header, String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory
from alicia_d_driver.msg import PhysicalReferenceState, CommittedSdkReference
from alicia_flexible_grasp_supervisor.msg import GraspState

stage = Path(__file__).resolve().parent
plan = json.loads((stage / 'plan.json').read_bytes())
work = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(work / 'tools'))
from experiment_storage import select
store = select('ssd', config_path=work / '.runtime/experiment_storage.json')
out = Path(plan['out'])
assert store.validate(out)['filesystem_uuid'] == '32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
target = out / 'instrumented_cleanup.json'
assert not target.exists()
assert (out / 'manual_cleanup_continued.json').exists()
rospy.init_node('observe_original_manual_cleanup', anonymous=True, disable_rosout=True)
master = rosgraph.Master(rospy.get_name())
assert dict(master.getSystemState()[2]).get('/supervisor/cleanup_physical_reference_manual') == ['/motion_gateway']
assert rospy.get_param('/gui/joint_direct_mode') is True
manual = rospy.wait_for_message('/gui/joint_direct_mode', Bool, timeout=3)
assert manual.data is True and manual._connection_header.get('callerid') == '/alicia_supervisor_gui'
task = rospy.wait_for_message('/grasp/state', GraspState, timeout=3)
assert task.active is False and task._connection_header.get('callerid') == '/grasp_task_node'
for topic in ('/alicia_controller/follow_joint_trajectory/status', '/hand_controller/follow_joint_trajectory/status'):
    s = rospy.wait_for_message(topic, GoalStatusArray, timeout=3)
    assert not any(g.status in (0, 1, 6, 7) for g in s.status_list)
epoch = rospy.wait_for_message('/alicia_d/control_reference_epoch', Header, timeout=3)
assert epoch.stamp.to_nsec() == 1795516593649300786
for topic in ('/alicia_d/physical_reference_state', '/bessica_d_hw_interface/physical_reference_state'):
    s = rospy.wait_for_message(topic, PhysicalReferenceState, timeout=3)
    assert s.phase == 6 and s.output_gated and s.evidence_valid and s.pending_complete
    assert s.stationary and s.manual_reference and s.epoch_ns == epoch.stamp.to_nsec()

events, latest, dropped = [], {}, 0
lock = threading.Lock()
def receive(topic, m):
    global dropped
    row = dict(topic=topic, mono_ns=time.monotonic_ns(), receive_ros_ns=rospy.Time.now().to_nsec(),
               caller=m._connection_header.get('callerid'))
    if hasattr(m, 'header'):
        row.update(stamp_ns=m.header.stamp.to_nsec(), frame_id=m.header.frame_id)
    if isinstance(m, PhysicalReferenceState):
        for name in ('phase', 'code', 'evidence_valid', 'pending_complete', 'stationary', 'manual_reference',
                     'epoch_ns', 'request_sequence', 'output_gated', 'sdk_stamp_ns', 'encoder_stamp_ns',
                     'controller_stamp_ns', 'prepared_ns', 'goal_observed', 'goal_terminal', 'goal_status'):
            row[name] = getattr(m, name)
        row.update(sdk_counts=list(m.sdk_counts), controller=list(m.physical_reference_rad))
    elif isinstance(m, JointTrajectoryControllerState):
        row.update(names=list(m.joint_names), positions=list(m.desired.positions),
                   velocities=list(m.desired.velocities), accelerations=list(m.desired.accelerations))
    elif isinstance(m, CommittedSdkReference):
        row.update(stamp_ns=m.sdk.header.stamp.to_nsec(), reference_stamp_ns=m.reference.header.stamp.to_nsec(),
                   reference_mode=m.reference.header.frame_id, positions=list(m.sdk.position))
    elif isinstance(m, JointState):
        row.update(names=list(m.name), positions=list(m.position), velocities=list(m.velocity))
    elif isinstance(m, JointTrajectory):
        row.update(names=list(m.joint_names), points=[dict(positions=list(p.positions),
                   velocities=list(p.velocities), accelerations=list(p.accelerations),
                   time_ns=p.time_from_start.to_nsec()) for p in m.points])
    elif isinstance(m, GoalStatusArray):
        row['statuses'] = [dict(id=s.goal_id.id, stamp_ns=s.goal_id.stamp.to_nsec(), status=s.status) for s in m.status_list]
    elif isinstance(m, (Bool, String)):
        row['data'] = m.data
    with lock:
        latest[topic] = row
        if len(events) < 10000:
            events.append(row)
        else:
            dropped += 1

topics = [('/alicia_d/physical_reference_state', PhysicalReferenceState),
          ('/bessica_d_hw_interface/physical_reference_state', PhysicalReferenceState),
          ('/alicia_controller/state', JointTrajectoryControllerState),
          ('/alicia_controller/command', JointTrajectory),
          ('/alicia_d/accepted_joint_states', JointState),
          ('/alicia_d/committed_sdk_reference', CommittedSdkReference),
          ('/alicia_d/actuation_status', String),
          ('/gui/joint_direct_mode', Bool),
          ('/alicia_controller/follow_joint_trajectory/status', GoalStatusArray)]
subs = [rospy.Subscriber(t, kind, lambda m, topic=t: receive(topic, m), queue_size=100) for t, kind in topics]
report = dict(kind='single_instrumented_original_recovery', grasp_submitted=False,
              purpose='capture first reject edge; no changed gates, clocks, retries or raw commands')
try:
    time.sleep(1.)
    with lock:
        assert len(events) > 100 and all(t in latest for t, _ in topics if t != '/alicia_controller/command')
        for t in ('/alicia_d/physical_reference_state', '/bessica_d_hw_interface/physical_reference_state'):
            assert all(latest[t][k] for k in ('evidence_valid', 'pending_complete', 'stationary', 'manual_reference', 'output_gated'))
    report['called_mono_ns'] = time.monotonic_ns()
    r = rospy.ServiceProxy('/supervisor/cleanup_physical_reference_manual', Trigger)()
    report.update(returned_mono_ns=time.monotonic_ns(), success=r.success, response=json.loads(r.message))
    time.sleep(1.)
except BaseException as exc:
    report['error'] = repr(exc)
    raise
finally:
    for sub in subs:
        sub.unregister()
    with lock:
        report.update(events=events, dropped=dropped, last_states=latest)
    with target.open('x') as f:
        json.dump(report, f, ensure_ascii=False, indent=2)
    print(json.dumps(dict(path=str(target), success=report.get('success'),
                         reason=report.get('response', {}).get('reason'), events=len(events), dropped=dropped)))
