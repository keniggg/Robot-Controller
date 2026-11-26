"""Bounded read-only runtime inventory for an approved calibration/model switch."""
import os,sys,json,hashlib,socket,time,threading
from pathlib import Path
socket.setdefaulttimeout(3)
import rosgraph,rospy,xmlrpc.client
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from actionlib_msgs.msg import GoalStatusArray
out=Path(sys.argv[1]);assert not out.exists()
M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance');assert out.resolve().parent==M
out.mkdir();(out/'ros').mkdir();os.environ['ROS_LOG_DIR']=str(out/'ros')
master=rosgraph.Master('/approved_pair_readonly_inventory');pub,sub,services=master.getSystemState();allnodes=sorted(set(n for _,nn in pub+sub+services for n in nn));nodes={}
for n in allnodes:
 uri=master.lookupNode(n)
 try:
  code,msg,pid=xmlrpc.client.ServerProxy(uri).getPid('/approved_pair_readonly_inventory');p=Path('/proc',str(pid));cmd=p.joinpath('cmdline').read_bytes().split(b'\0')
  # Store process arguments only; no environment credentials or access files.
  nodes[n]=dict(uri=uri,pid=pid,cmdline=[x.decode(errors='replace') for x in cmd if x],start_ticks=p.joinpath('stat').read_text().rsplit(')',1)[1].split()[19])
 except Exception as e:nodes[n]=dict(uri=uri,error=type(e).__name__+': '+str(e))
names=master.getParamNames();keys=['/robot_description','/handeye','/grasp/mode_selection','/grasp_mode/selection','/grasp/selection','/gui/joint_direct_mode','/grasp_6d/remote/server_url','/mujoco_digital_twin/server_url','/mujoco_digital_twin/enabled','/mujoco_digital_twin/unknown_lift_gate_enabled']
keys+= [n for n in names if any(s in n for s in ['model_xml','urdf_path','model_sha256']) and not any(s in n.lower() for s in ['token','key','credential'])]
params={k:master.getParam(k) for k in set(keys) if k in names}
for n in ['/alicia_d_driver_node/software_temperature_monitoring_enabled','/alicia_d_driver_node/temperature_poll_rate_hz']:params[n]=master.getParam(n)
desc=params.pop('/robot_description');(out/'robot_description.before.urdf').write_text(desc)
topics=dict(master.getPublishedTopics('/'));chosen={t:kind for t,kind in topics.items() if (kind in ['std_msgs/String','actionlib_msgs/GoalStatusArray'] and any(k in t for k in ['grasp','actuation_status','controller','motion_gateway','mode_selection'])) or t in ['/alicia_d/accepted_joint_states','/alicia_d/control_reference','/alicia_d/sdk_command']}
rows=[];lock=threading.Lock()
def recv(topic,msg):
 r=dict(topic=topic,receipt_ns=time.time_ns(),receipt_monotonic_ns=time.monotonic_ns(),caller_id=getattr(msg,'_connection_header',{}).get('callerid'))
 if isinstance(msg,JointState):r.update(stamp_ns=msg.header.stamp.to_nsec(),name=list(msg.name),position=list(msg.position),frame_id=msg.header.frame_id)
 elif isinstance(msg,GoalStatusArray):r['statuses']=[dict(id=s.goal_id.id,stamp_ns=s.goal_id.stamp.to_nsec(),status=s.status,text=s.text) for s in msg.status_list]
 else:
  try:r['value']=json.loads(msg.data)
  except Exception:r['value']=msg.data
 with lock:
  if len(rows)<2000:rows.append(r)
rospy.init_node('approved_pair_readonly_inventory',anonymous=True,disable_signals=True)
classes={'std_msgs/String':String,'actionlib_msgs/GoalStatusArray':GoalStatusArray,'sensor_msgs/JointState':JointState}
ss=[rospy.Subscriber(t,classes[k],lambda msg,t=t:recv(t,msg),queue_size=30) for t,k in chosen.items() if k in classes]
time.sleep(3)
for s in ss:s.unregister()
data=dict(time_ns=time.time_ns(),nodes=nodes,parameters=params,robot_description_sha256=hashlib.sha256(desc.encode()).hexdigest(),published_topics=chosen,system_state={'publishers':pub,'subscribers':sub,'services':services},messages=rows,physical_commands=0)
with (out/'inventory.json').open('x') as f:json.dump(data,f,indent=2,ensure_ascii=False)
print('OUTPUT',out)
for n,p in nodes.items():
 if any(k in n for k in ['alicia','grasp','motion','robot_state','handeye','move_group','camera','charuco','gui','perception']):print('NODE',n,p.get('pid'),p.get('cmdline'))
print('MODEL',data['robot_description_sha256']);print('PARAMS',params)
latest={r['topic']:r for r in rows}
for t,r in latest.items():
 if 'position' not in r:print('STATE',t,r.get('value',r.get('statuses')))
