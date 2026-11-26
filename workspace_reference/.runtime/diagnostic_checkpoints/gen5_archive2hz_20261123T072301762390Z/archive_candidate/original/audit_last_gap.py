from pathlib import Path
import json,numpy as np,rosbag
p=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/gen5_wide_routed_settle20_20261123T055334548100Z_initial_j6')
events=[json.loads(s) for s in (p/'events.jsonl').read_text().splitlines()];failure=next(x['ros_stamp_ns'] for x in events if x['event']=='passive_failure_tail_started')
topics=['/alicia_d/accepted_joint_states','/alicia_d/control_reference','/alicia_d/sdk_command','/alicia_d/actuation_status','/alicia_d/control_reference_epoch','/charuco/quality']
rows={t:[] for t in topics}
with rosbag.Bag(str(p/'evidence.bag')) as bag:
 for t,m,receipt in bag.read_messages(topics=topics):
  row={'receipt_ns':receipt.to_nsec()}
  if hasattr(m,'header'):
   row.update(stamp_ns=m.header.stamp.to_nsec(),frame=m.header.frame_id)
   if hasattr(m,'position'):row['q']=list(m.position)
  elif t.endswith('/quality'):row['stamp_ns']=json.loads(m.data)['source_stamp_ns']
  elif hasattr(m,'stamp'):row['stamp_ns']=m.stamp.to_nsec()
  else:row['value']=m.data
  rows[t].append(row)
summary={}
for t,a in rows.items():
 if not a:continue
 result={'count':len(a)}
 if 'stamp_ns' in a[0]:
  pairs=list(zip(a,a[1:]));result['largest_receive_gap']=max(pairs,key=lambda x:x[1]['receipt_ns']-x[0]['receipt_ns']) if pairs else []
  result['max_receive_gap_ms']=max((y['receipt_ns']-x['receipt_ns'])/1e6 for x,y in pairs) if pairs else None
  result['around_failure']=[r for r in a if abs(r['receipt_ns']-failure)<1_000_000_000]
  result['max_source_gap_ms']=max((y['stamp_ns']-x['stamp_ns'])/1e6 for x,y in pairs) if pairs else None
 else:result['values']=list(dict.fromkeys(r['value'] for r in a))
 summary[t]=result
out={'failure_ros_ns':failure,'topics':summary,'original_failure_preserved':True}
Path('/tmp/gen5_wide_last_gap.json').write_text(json.dumps(out,indent=2))
for t,v in summary.items():
 print(t,json.dumps(v if 'values' in v else {k:v[k] for k in ['count','max_receive_gap_ms','max_source_gap_ms','largest_receive_gap']},ensure_ascii=False))
