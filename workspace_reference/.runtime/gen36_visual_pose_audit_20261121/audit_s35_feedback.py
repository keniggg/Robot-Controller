"""Read selected timing/guard evidence from a closed bag and historical supervisor logs."""
import hashlib,json,sys
from collections import Counter
from pathlib import Path
import rosbag
M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
N=M/'gen36_board_resume_real_a03';S=M/'gen36_board_a03_s35_j6';L=M.parent/'ros_log/full_latest_gen36_direct_20261122t02231795343025z'
D=N/'corridor_segment_s34'
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime')
def dig(v): return hashlib.sha256(v).hexdigest()
def load(f):return json.loads(f.read_bytes())
bag=S/'evidence.bag'
summary=load(S/'terminal.json')
assert summary['archive_writer']['archive_complete'] and summary['commands_published']==0 and summary['status']=='failed'
# Use only timing, IDs and discrete state flags; omit numeric diagnostic payload.
names=['accepted_joint_states','control_reference','sdk_command','sdk_diagnostics','feedback_ready','protection_latched','actuation_status','control_reference_epoch']
topics=['/alicia_d/'+n for n in names]
cols={}
with rosbag.Bag(str(bag)) as b:
    for topic in topics:
        k=topic.rsplit('/',1)[1];arr=[];vals=Counter()
        for _,m,t in b.read_messages(topics=[topic]):
            a=dict(received_ns=t.to_nsec())
            if hasattr(m,'header'):a.update(source_ns=m.header.stamp.to_nsec(),seq=m.header.seq)
            if k in ('feedback_ready','protection_latched','actuation_status'):vals[str(m.data)]+=1
            elif k=='control_reference_epoch':a['epoch_ns']=m.stamp.to_nsec()
            elif k in ('accepted_joint_states','control_reference','sdk_command'):vals[m.header.frame_id]+=1
            arr.append(a)
        cols[k]=dict(timing=arr,state_counts=dict(vals),max_callback_interval_ms=max(((v['received_ns']-u['received_ns'])/1e6 for u,v in zip(arr,arr[1:])),default=None))
watch=[]
for i,s in enumerate((L/'watch.jsonl').open('rb'),1):
    r=json.loads(s);ts=r['recorded_ns']
    if 1795330071000000000<=ts<=1795330079000000000:
        state=r['state']
        watch.append(dict(line=i,raw_line_sha256=dig(s),recorded_ns=ts,feedback=state['feedback'],
               feedback_message_count=r['counts']['feedback'],paired_rgbd_count_past_s=r['synchronized_rgbd_pairs_last_sec'],motion=state['motion_enabled']))
camera=[]
for i,s in enumerate((L/'core.log').open('rb'),1):
    if b'1795330077.638437' not in s or b'Camera backend read stages:' not in s:continue
    v=json.loads(s.split(b'Camera backend read stages: ',1)[1])
    camera.append(dict(line=i,raw_line_sha256=dig(s),host_wait=v['host_wait'],result=v['result'],failed_stage=v['failed_stage']))
assert len(watch)==3 and len(camera)==1
late=load(N/'s35_later_passive.json');accepted=cols['accepted_joint_states']['timing'];ref=cols['control_reference']['timing']
assert all(a['seq']+1==b['seq'] for a,b in zip(accepted,accepted[1:]))
compare=dict(last_local_accepted=accepted[-1],independent_feedback=watch[1],
   source_ns_delta_ms=(watch[1]['feedback']['value']['stamp_ns']-accepted[-1]['source_ns'])/1e6,
   local_wire_reference_stall_ms=(ref[-1]['received_ns']-ref[-1]['source_ns'])/1e6)
equal_tf=False
with rosbag.Bag(str(bag)) as b:
    for _,m,t in b.read_messages(topics=['/tf']):
        if any(x.child_frame_id=='Link1' and x.header.stamp.to_nsec()==watch[1]['feedback']['value']['stamp_ns'] for x in m.transforms):
            compare['local_joint_tf_same_stamp_receipt_ns']=t.to_nsec();equal_tf=True
assert equal_tf
files=[bag,S/'terminal.json',S/'events.jsonl',D/'s35_command.json',D/'s35_stderr.log',D/'s35_exit.json',N/'s35_later_passive.json',L/'passive_watch.py',W/'bounded_joint_response_diagnostic.py',W/'bounded_wrist_response_diagnostic.py',W/'bounded_motor_centering.py',W/'bounded_board_centering.py',Path('/tmp/gen36_calibration_wide_UtseSJdG/wider_board_step.py'),Path(__file__).resolve()]
sources={str(f):dig(f.read_bytes()) for f in files}
output=dict(status='offline_audit',original_rejection=summary['reason'],exit_code=load(D/'s35_exit.json'),command_count=summary['commands_published'],writer=summary['archive_writer'],topics=cols,
    independent_watch_source=str(L/'watch.jsonl'),independent_watch=watch,camera_log_source=str(L/'core.log'),camera_overlap=camera,evidence=compare,later_passive_summary=late['summary'],sources=sources,
    measurement_semantics=[
        'Feedback.header.stamp is the ROS timestamp on the driver-published accepted SDK feedback, not a hardware-clock timestamp. The independent watcher captures callback age with its local monotonic clock and stores the latest source stamp, caller and cumulative count per occasional snapshot.',
        'The bag clock for accepted/reference is sampled in the base receive() after wrapping callbacks have already acquired/released the shared RLock twice and immediately before base reacquires it to insert into the cache. Async disk write uses that supplied stamp. This is not TCP arrival, disk write completion, or the lock-acquisition monotonic timestamp.',
        'Original line 288 guard reports empty accepted, age since base insertion >0.3s, missing wire reference outside initial/sync, or no epoch. The run had passed await_initial before entering stable_hold_recording(3.). Reference/accepted deques were populated, the latched epoch was received, and the normal path has no reset inside the hold. Thus the guard is traceable to stale local accepted callbacks. The exact monotonic age at guard was not logged.',
        'The S35 write/elaboration path and independent ROS master share host ROS time for comparisons. Same-source header comparisons require no timestamp subtraction between hosts. Independent camera host_wait provides its own sampled wall and monotonic boundaries.'],
    findings=[
        'The independent watcher received a newer accepted joint sample within the local terminal gap. An arm-wide persistent disconnection is unsupported; this does not prove every SDK source interval was normal.',
        'The local bag shows accumulated callbacks for multiple topics. The wire reference sampled on the driver was available more than half a second before its local base callback. TF of the same source time as the independent accepted sample reached the local base callback later.',
        'A separate camera host wait overlaps the observation gap. No same-run data instrument lock hold times, subscriber dispatch, Python scheduling/GIL, VM scheduler, or USB arbitration. The data do not assign either delay as the cause of the other.',
        'Potential shared lock sites from source only: bounded_joint_response_diagnostic.py:126–127,193–246; bounded_board_centering.py:158–175 caches/JSON parse under the same lock; bounded_wrist_response_diagnostic.py:266–287 loops over the quality cache under that lock (bounded at 40). S35 failed during stable hold before any baseline snapshot or motion proof. Wrist image archive operations are outside the lock (288–295). No same-run long lock hold is observed.'],
    publication_by_guard=False)
path=Path(sys.argv[1]); 
with path.open('x') as f:json.dump(output,f,indent=2,ensure_ascii=False,allow_nan=False)
print('Independent minus local accepted/header ms',compare['source_ns_delta_ms'],'reference source-to-local-ms',compare['local_wire_reference_stall_ms'],'local TF receipt',compare['local_joint_tf_same_stamp_receipt_ns'],'camera wait',camera[0]['host_wait']['elapsed_sec'])
