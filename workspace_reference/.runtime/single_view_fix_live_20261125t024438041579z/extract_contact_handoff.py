import json,hashlib,sys
from pathlib import Path
import rosbag,rospy
import yaml
s=Path(__file__).resolve().parent;p=json.loads((s/'plan.json').read_text());w=Path(p['worktree']);out=Path(json.loads((s/'output.json').read_text())['output']);sys.path.insert(0,str(w/'tools'));from experiment_storage import select
select('ssd',config_path=w/'.runtime/experiment_storage.json').validate(out)
r=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/grasp_records/20261125T025051.773630Z_8e90e602a4ad458b8c06137f3ffc5b87');assert json.loads((r/'recorder_outcome.json').read_text())['bag_closed'];rows=[]
topics=['/grasp_mode/contact_station_retirement_request','/grasp_mode/contact_station_retirement_ack','/perception/unknown/detector_status','/grasp/near_field_phase','/grasp/state','/grasp/task_event','/grasp_mode/observe_return_measurement_request','/grasp_mode/observe_return_measurement_ack']
with rosbag.Bag(str(r/'keyframes.bag'),'r') as bag:
 for topic,msg,t in bag.read_messages(topics=topics):
  if topic=='/perception/unknown/detector_status' and not 1795575140_000000000<=t.to_nsec()<=1795575149_000000000:continue
  if hasattr(msg,'data'):
   try:data=json.loads(msg.data)
   except ValueError:data=msg.data
  else:data=yaml.safe_load(str(msg))
  rows.append(dict(topic=topic,bag_stamp_ns=t.to_nsec(),data=data))
f=out/'contact_station_handoff_events.json';assert not f.exists();f.write_text(json.dumps(dict(source=str(r/'keyframes.bag'),events=rows),ensure_ascii=False,indent=2)+'\n')
print('SAVED',f,'events',len(rows))
for row in rows:
 if '/contact_station_' in row['topic'] or (row['topic']=='/perception/unknown/detector_status' and row['bag_stamp_ns']>=1795575146_000000000):print(json.dumps(row,ensure_ascii=False)[:7200])
