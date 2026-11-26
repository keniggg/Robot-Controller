from pathlib import Path
import hashlib
import json
import rosbag

S=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_frozen_no_skin_20261012T021050Z')
R=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/grasp_records/20261012T131015.007765Z_ca31b008d8ab4f9aa749a6c9ef9032a5')
assert Path('/media/zhuyupei/SanStand').is_mount()
manifest=json.loads((R/'manifest.json').read_text())
assert manifest['state']=='complete' and manifest['recorder_closed'] is True
assert not list(R.glob('*.active'))
out=S/'gen10_analysis/authority_revocation_independent'
out.mkdir(parents=True,exist_ok=False)
topics=['/grasp/state','/grasp_6d/plan_enriched','/grasp_6d/object_geometry',
 '/gui/joint_direct_mode','/alicia_d/motion_enabled',
 '/alicia_d/protection_latched','/demonstration','/alicia_d/control_reference_epoch',
 '/grasp_mode/observe_return_session','/grasp_mode/observe_return_ack',
 '/grasp_mode/observe_return_measurement_request','/grasp_mode/observe_return_measurement_ack',
 '/grasp/near_field_phase','/grasp_mode/initial_preflight_attempt']
events=[];state_changes=[];last={};attempts=[];counts={};pending=[]
with rosbag.Bag(str(R/'keyframes.bag'),'r') as bag:
 for topic,msg,t in bag.read_messages(topics=topics):
  ns=t.to_nsec(); counts[topic]=counts.get(topic,0)+1
  row=dict(topic=topic,bag_ns=ns)
  if hasattr(msg,'header'):row['source_ns']=msg.header.stamp.to_nsec()
  if topic in ('/gui/joint_direct_mode','/alicia_d/motion_enabled','/alicia_d/protection_latched','/demonstration'):
   row['value']=msg.data
   if last.get(topic,object())!=msg.data:state_changes.append(row);last[topic]=msg.data
   continue
  if topic=='/alicia_d/control_reference_epoch':
   row['value']=msg.stamp.to_nsec()
   if last.get(topic)!=row['value']:state_changes.append(row);last[topic]=row['value']
   continue
  if topic=='/grasp_mode/initial_preflight_attempt':
   attempts.append(json.loads(msg.data));continue
  if topic=='/grasp/state':
   row.update(state=msg.state,stage=msg.stage,active=msg.active,success=msg.success,reason=msg.message)
   if last.get(topic)!=(msg.state,msg.active,msg.message):events.append(row);last[topic]=(msg.state,msg.active,msg.message)
   continue
  if not 1791810678000000000<=ns<=1791810681000000000:continue
  if topic in ('/grasp_6d/plan_enriched','/grasp_6d/object_geometry'):
   row.update(valid=msg.valid,target_track_id=msg.target_track_id)
   if topic.endswith('object_geometry'):
    row['reason']=msg.failure_reason
    if not msg.valid and msg.failure_reason.startswith('TARGET_PROCESSING_PENDING:'):
     value=json.loads(msg.failure_reason.partition(':')[2]);pending.append(dict(row,payload=value))
   else:row.update(plan_id=msg.plan_id,reason=msg.diagnostic)
   events.append(row)
  elif hasattr(msg,'data'):
   try:row['value']=json.loads(msg.data)
   except ValueError:row['value']=msg.data
   events.append(row)
  elif topic=='/grasp/near_field_phase':
   row.update(active=msg.active,phase_id=msg.phase_id)
   events.append(row)
artifact=dict(manifest_sha256=hashlib.sha256((R/'manifest.json').read_bytes()).hexdigest(),
 bag_sha256=hashlib.sha256((R/'keyframes.bag').read_bytes()).hexdigest(),
 record_state=manifest['state'],result=manifest['result'],recorder_closed=True,
 topics_read=topics,counts=counts,events=events,state_changes=state_changes,
 initial_preflight_attempts=attempts,pending_geometry=pending)
(out/'closed_events.json').write_text(json.dumps(artifact,indent=2,ensure_ascii=False)+'\n')
print('OUTPUT',out/'closed_events.json')
for row in events:
 value={k:v for k,v in row.items() if k!='value'}
 if 'reason' in value:value['reason']=value['reason'][:200]
 if 'value' in row:value['summary']={k:v for k,v in row['value'].items() if k in ('phase','view_index','view_plan_id','stamp_ns','state','reason','request_id','lease_id')}
 print(json.dumps(value,ensure_ascii=False))
print('STATE_CHANGES',json.dumps(state_changes,ensure_ascii=False))
