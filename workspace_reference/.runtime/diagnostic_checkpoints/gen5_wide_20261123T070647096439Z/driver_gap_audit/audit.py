from pathlib import Path
import bisect,csv,json,hashlib
import rosbag
here=Path(__file__).resolve().parent
src=Path('/tmp/gen5_second_gap_correlated.json')
doc=json.loads(src.read_bytes())
bag=Path(doc['source_step'])/'evidence.bag'
t0=doc['original_failure_ros_ns']
raw=[];accepted=[]
with rosbag.Bag(str(bag)) as b:
 for topic,msg,r in b.read_messages(topics=['/alicia_d/sdk_diagnostics','/alicia_d/accepted_joint_states']):
  row=[msg.header.stamp.to_nsec(),r.to_nsec(),msg.header.seq]
  if topic.endswith('sdk_diagnostics'):
   if any(any(x.key=='joint_evidence' and x.value=='raw_before_acceptance_filter' for x in st.values) for st in msg.status): raw.append(row)
  else:
   assert msg.header.frame_id=='sdk_measured';accepted.append(row)
rr=[x[0] for x in raw]
ids=[bisect.bisect_right(rr,a[0])-1 for a in accepted]
pairs=[(raw[i],a) for i,a in zip(ids,accepted) if i>=0 and 0 <= a[0]-rr[i]<5_000_000]
assert len(set(r[0] for r,_ in pairs))==len(pairs)
wl=[t0-1_500_000_000,t0+1_500_000_000]
window=[(r,a) for r,a in pairs if wl[0]<=a[0]<=wl[1]]
rows=[]
for (r0,a0),(r1,a1) in zip(window,window[1:]):
 ready=[v['receipt_ns'] for v in doc['topic_rows']['/alicia_d/feedback_ready'] if a0[1]<v['receipt_ns']<a1[1]]
 rows.append([a1[2],a0[0],a1[0],(r1[0]-r0[0])/1e6,(a1[0]-a0[0])/1e6,(a1[0]-r1[0])/1e6,len(ready)])
with (here/'raw_parser_accepted.csv').open('x') as f:
 w=csv.writer(f); w.writerow(['accepted_seq_end','accepted_start_ns','accepted_end_ns','raw_parser_gap_ms','accepted_gap_ms','end_raw_parser_to_accepted_ms','ready_receipts_strictly_inside_accepted_receipt_gap']);w.writerows(rows)
sel=[x for x in rows if x[4]>290 or x[4]<1]
def digest(path):
 h=hashlib.sha256()
 with path.open('rb') as f:
  for a in iter(lambda:f.read(1024**2),b''):h.update(a)
 return h.hexdigest()
driver=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/real-arm/alicia_d_driver')
sr=[src,bag,driver/'src/alicia_d_driver_node.cpp',driver/'src/serial_communicator.cpp',driver/'src/gripper_stroke_snapshot.cpp',driver/'include/alicia_d_driver/serial_communicator.hpp',driver.parents[2]/'devel/lib/alicia_d_driver/alicia_d_driver_node']
result=dict(full_bag_raw_joint=len(raw),full_bag_accepted=len(accepted),full_bag_unique_raw_accepted_pairs_within_5ms=len(pairs),full_bag_raw_to_accepted_median_max_us=[sorted((a[0]-r[0])/1e3 for r,a in pairs)[len(pairs)//2],max((a[0]-r[0])/1e3 for r,a in pairs)],selected=sel,core_log_path=doc['camera_log_path'],source_sha256={str(p):digest(p) for p in sr},input_time_bases='incoming host parser ROS timestamp, not device. Ready Bool and actuation string have bag receipt only.')
with (here/'record.json').open('x') as f:json.dump(result,f,indent=2)
print({k:v for k,v in result.items() if k not in ('source_sha256', 'core_log_path')})
