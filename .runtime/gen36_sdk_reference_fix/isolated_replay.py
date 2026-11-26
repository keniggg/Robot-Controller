from pathlib import Path
import bisect, collections, copy, itertools, json, os, time

import rosbag
import rospy
from rosgraph_msgs.msg import Clock
from alicia_d_driver.msg import CommittedSdkReference
from alicia_d_driver.srv import SetPhysicalReference,SetPhysicalReferenceRequest
from sensor_msgs.msg import JointState

assert os.environ["ROS_MASTER_URI"]=="http://127.0.0.1:21873"
assert not Path("/dev/ttyACM0").exists()
root=Path("/home/zhuyupei/ssd_data/实验记录/Robot-Controller")
data=root/"ros_log/gen36_d405_direct_20261122_02"
current=json.loads((data/"sdk_correlation.json").read_bytes())
previous=json.loads((data/"previous_endpoint_comparison.json").read_bytes())
def stamp(ns):
    return rospy.Time(ns//10**9,ns%10**9)
def make(row):
    m=JointState()
    m.header.stamp=stamp(row["stamp_ns"]);m.header.frame_id=row["frame"]
    m.name=row["names"];m.position=row["positions"]
    return m
def paired(sdk,reference):
    sm={m.header.stamp.to_nsec():m for m in sdk}
    rm={m.header.stamp.to_nsec():m for m in reference}
    assert sorted(sm)==sorted(rm) and len(sm)==len(sdk)
    return [(t,CommittedSdkReference(sdk=sm[t],reference=rm[t])) for t in sorted(sm)]
current_pairs=paired([make(row) for row in current["sdk"]],[make(row) for row in current["ref"]])
prior_topics=["/alicia_d/sdk_command","/alicia_d/control_reference"]
packets={t:[] for t in prior_topics}
with rosbag.Bag(str(Path(previous['record'])/"keyframes.bag")) as bag:
    for topic,m,_ in bag.read_messages(topics=prior_topics,start_time=stamp(1795341704700000000),end_time=stamp(1795341706600000000)):
        packets[topic].append(m)
prior_pairs=paired(*[packets[t] for t in prior_topics])
rospy.init_node("sdk_archive_replay",disable_rosout=True)
assert rospy.get_param("/use_sim_time") is True
clockpub=rospy.Publisher("/clock",Clock,queue_size=4,latch=True)
inject=rospy.Publisher("/fixture/confirmed_write",CommittedSdkReference,queue_size=4)
unauthorized=rospy.Publisher("/alicia_d/committed_sdk_reference",CommittedSdkReference,queue_size=4)
def wait(cond,timeout=3):
    deadline=time.monotonic()+timeout
    while time.monotonic()<deadline:
        val=cond()
        if val:return val
        time.sleep(.005)
    raise AssertionError("fixture did not reach expected state")
def tick(ns):
    clockpub.publish(Clock(clock=stamp(ns)))
    time.sleep(.006)
calls=[]
for prefix in ("/alicia_d","/bessica_d_hw_interface"):
    n=prefix+"/physical_reference"
    rospy.wait_for_service(n,timeout=5);calls.append(rospy.ServiceProxy(n,SetPhysicalReference))
def snap():
    return [call(SetPhysicalReferenceRequest(operation=0)).state for call in calls]
wait(lambda:inject.get_num_connections()==2 and unauthorized.get_num_connections()>=1)
time.sleep(.25)
observed={}
def check_commit(ns,msg):
    tick(ns+1000000)
    inject.publish(msg)
    expected=msg.reference.header.frame_id=="sdk_manual"
    def both():
        states=snap()
        if all(s.sdk_stamp_ns==ns and s.manual_reference==expected and s.pending_complete for s in states):
            assert [*states[0].sdk_counts]==[*states[1].sdk_counts]
            return states
    states=wait(both)
    observed[ns]=[s.sdk_stamp_ns for s in states]
for ns,msg in prior_pairs+current_pairs:check_commit(ns,msg)
last,msg=current_pairs[-1]
# Messages on the private inter-process topic must still come from the driver.
wrong=copy.deepcopy(msg);wrong.sdk.header.stamp=wrong.reference.header.stamp=stamp(last+10**7)
unauthorized.publish(wrong);time.sleep(.04)
assert all(s.sdk_stamp_ns==last for s in snap())
# Replays and a mismatched commit clear usable evidence at both endpoints.
inject.publish(msg);wait(lambda:all(s.sdk_stamp_ns==0 and not s.pending_complete for s in snap()))
check_commit(last+10000000,wrong)
bad=copy.deepcopy(wrong);bad.sdk.header.stamp=stamp(last+15000000)
inject.publish(bad);wait(lambda:all(s.sdk_stamp_ns==0 and not s.manual_reference for s in snap()))
next_ns=last+20000000
new=copy.deepcopy(msg);new.sdk.header.stamp=new.reference.header.stamp=stamp(next_ns)
new.reference.header.frame_id="sdk_tracking"
new.sdk.position[0]+=.01;new.reference.position[0]=new.sdk.position[0]
check_commit(next_ns,new)
tick(next_ns+501000000)
wait(lambda:all(not s.evidence_valid and not s.stationary for s in snap()))
stamps=[t for t,_ in current_pairs]
compared=[x for x in current["driver"] if stamps[0]<=x["stamp_ns"]<stamps[-1]]
lagging=[x for x in compared if x['sdk_ns']!=stamps[bisect.bisect_right(stamps,x['stamp_ns'])-1]]
assert all(not x['pending'] for x in lagging)
case=next(x for x in previous['rows'] if x['phase']==2 and x['lagging'] and x['pending_complete'] is False)
assert observed[case['latest_commit_ns']]==[case['latest_commit_ns']]*2
assert all(stamps[bisect.bisect_right(stamps,x['stamp_ns'])-1] in observed for x in lagging)
summary=dict(current_archive_pairs=len(current_pairs),previous_endpoint_archive_pairs=len(prior_pairs),driver_reports_compared=len(compared),lagging_reports_with_preceding_commit_replayed=len(lagging),previous_idle_commit_verified_on_both_endpoints=case['latest_commit_ns'],negative_cases=['wrong ROS publisher','duplicate stamp','mismatched pair','mode change and changed words','stale evidence'],scope='Both native reference adapters on a private master, historical SDK bytes and stamps with fixture feedback. No serial device or trajectory controller.')
path=Path(os.environ["REPLAY_OUT"])/"replay.json"
with path.open("x") as f:json.dump(summary,f,indent=2)
print(json.dumps(summary))
