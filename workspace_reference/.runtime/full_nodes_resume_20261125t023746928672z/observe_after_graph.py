"""Read-only startup observation; subscriber only, no controller services."""
import hashlib,json,math,time,urllib.request,xmlrpc.client
from pathlib import Path
import numpy as np
import cv2
import rospy,roslib.message
OUT=Path(Path('/tmp/current_handeye_restart_session').read_text().strip())
rospy.init_node('handeye_restart_readonly_observer',anonymous=True,disable_signals=True)
master=xmlrpc.client.ServerProxy('http://localhost:11311')
topics=dict(master.getPublishedTopics('/handeye_restart_readonly_observer','')[2])
wanted=['/alicia_d/accepted_joint_states','/alicia_d/physical_reference_state','/bessica_d_hw_interface/physical_reference_state','/grasp/state','/supervisor/camera/color/image_raw','/supervisor/camera/depth/image_raw','/charuco/quality']
wanted += [n for n in topics if ('enable_confirm' in n or n.endswith('/mode')) and n not in wanted]
records={n:[] for n in wanted};latest_image={};subs=[]
def callback(msg,topic):
    now=time.monotonic_ns();row=dict(received_monotonic_ns=now)
    if hasattr(msg,'header'):row.update(stamp_ns=msg.header.stamp.to_nsec(),seq=msg.header.seq,frame_id=msg.header.frame_id)
    if hasattr(msg,'position'):row.update(names=list(msg.name),position=list(msg.position))
    elif hasattr(msg,'width'):
        row.update(width=msg.width,height=msg.height,encoding=msg.encoding)
        if '/color/' in topic:latest_image[topic]=msg
    elif hasattr(msg,'data'):
        row['data']=msg.data if isinstance(msg.data,(str,int,float,bool)) else repr(msg.data)
    if len(records[topic])<2000:records[topic].append(row)
for topic in wanted:
    if topic in topics:
        cls=roslib.message.get_message_class(topics[topic]);assert cls is not None,(topic,topics[topic])
        subs.append(rospy.Subscriber(topic,cls,callback,callback_args=topic,queue_size=20))
begin=time.monotonic_ns();time.sleep(8);end=time.monotonic_ns()
for sub in subs:sub.unregister()
params={n:rospy.get_param(n,None) for n in ['/gui/joint_direct_mode','/alicia_d_driver_node/software_temperature_monitoring_enabled','/alicia_d_driver_node/temperature_poll_rate_hz','/alicia_d_driver_node/auto_torque_on_startup','/grasp_6d/remote/server_url','/grasp_6d/remote/require_candidate_depth','/mujoco_digital_twin/server_url','/camera/fps','/camera/publish_fps']}
health={}
for label,key in [('prediction','/grasp_6d/remote/server_url'),('local_twin','/mujoco_digital_twin/server_url')]:
    url=params[key].rstrip('/')+'/health';t=time.monotonic_ns()
    try:
        opener=urllib.request.build_opener(urllib.request.ProxyHandler({}))
        with opener.open(url,timeout=4) as response:raw=response.read(200000);status=response.status
        d=json.loads(raw);health[label]=dict(url=url,http_status=status,elapsed_sec=(time.monotonic_ns()-t)/1e9,sha256=hashlib.sha256(raw).hexdigest(),body=d)
    except Exception as exc:health[label]=dict(url=url,error=repr(exc),elapsed_sec=(time.monotonic_ns()-t)/1e9)
processes={}
nodes=sorted({n for section in master.getSystemState('/handeye_restart_readonly_observer')[2] for _,ns in section for n in ns})
for node in nodes:
    if 'readonly_observer' in node:continue
    try:
        uri=master.lookupNode('/handeye_restart_readonly_observer',node)[2]
        pid=xmlrpc.client.ServerProxy(uri).getPid('/handeye_restart_readonly_observer')[2]
        cmd=(Path('/proc')/str(pid)/'cmdline').read_bytes().replace(b'\0',b' ').decode()
        processes[node]=dict(pid=pid,node_uri=uri,command=cmd)
    except Exception as exc:processes[node]=dict(error=repr(exc))
for topic,msg in latest_image.items():
    pixels=np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.step)[:,:msg.width*3].reshape(msg.height,msg.width,3)
    if msg.encoding=='rgb8':pixels=pixels[:,:,::-1]
    assert msg.encoding in ('bgr8','rgb8')
    assert cv2.imwrite(str(OUT/'startup_current_rgb_v2.png'),pixels)
summary={}
for topic,rows in records.items():
    gaps=[(b['received_monotonic_ns']-a['received_monotonic_ns'])/1e9 for a,b in zip(rows,rows[1:])]
    summary[topic]=dict(count=len(rows),max_arrival_gap_sec=max(gaps) if gaps else None,first=rows[0] if rows else None,last=rows[-1] if rows else None)
report=dict(utc_ns=time.time_ns(),sample_sec=(end-begin)/1e9,parameters=params,topics_summary=summary,health=health,processes=processes,motion_commands=0,grasp_started=False,scope='Startup live verification only; camera screenshot is current and is not a board qualification or site-clearance claim')
with (OUT/'startup_observation_v2.json').open('x') as f:json.dump(report,f,ensure_ascii=False,indent=2)
with (OUT/'startup_passive_samples_v2.json').open('x') as f:json.dump(records,f,ensure_ascii=False,indent=2)
print(json.dumps(dict(out=str(OUT),parameters=params,topics_summary=summary,health={k:{a:b for a,b in v.items() if a!='body'} for k,v in health.items()},nodes=processes),ensure_ascii=False))
