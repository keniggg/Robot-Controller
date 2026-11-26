"""Static readback of the approved online pair; no action clients or motion publishers."""
import os,sys,json,hashlib,time,threading,socket,importlib.util,collections
from pathlib import Path
socket.setdefaulttimeout(3)
import numpy as np,rosgraph,rospy,tf2_ros,rosbag
from tf.transformations import quaternion_matrix
from sensor_msgs.msg import JointState,Image
from std_msgs.msg import String,Header
from actionlib_msgs.msg import GoalStatusArray
from moveit_msgs.srv import GetPositionFK,GetPositionFKRequest,GetPlanningScene,GetPlanningSceneRequest
from controller_manager_msgs.srv import ListControllers
from alicia_flexible_grasp.robot.stationary_following import accepted_stationary_window
R=Path('/home/zhuyupei/alicia_wa_full');W=R/'.worktrees/protocol-v3-upgrade';P=Path(__file__).resolve().parent;M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance');OUT=M/'handeye_pair_deployment_20261124_a01';V=OUT/('static_readback' if len(sys.argv)==1 else 'static_readback_'+sys.argv[1]);V.mkdir();(V/'ros').mkdir();os.environ['ROS_LOG_DIR']=str(V/'ros')
read=lambda p:json.loads(Path(p).read_text());sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def save(p,d):
 with Path(p).open('x') as f:json.dump(d,f,indent=2,ensure_ascii=False,allow_nan=False)
bundle=read(P/'BUNDLE.json');switch=read(OUT/'SWITCH_COMPLETED.json');before=read(M/'handeye_pair_deployment_20261124_a01_before/inventory.json');after=read(M/'handeye_pair_deployment_20261124_a01_after/inventory.json');control=read(OUT/'control_reference.before.json');cutoff=switch['source_cutoff_ns']
master=rosgraph.Master('/approved_pair_static_readback');rospy.init_node('approved_pair_static_readback',anonymous=True,disable_signals=True)
source=W/'.runtime/audit_joint_metric_identifiability.py';spec=importlib.util.spec_from_file_location('readback_metric',source);metric=importlib.util.module_from_spec(spec);spec.loader.exec_module(metric)
description=master.getParam('/robot_description');assert hashlib.sha256(description.encode()).hexdigest()==bundle['identity']['model_sha256'];fk=metric.MetricFk(description);config=master.getParam('/handeye');expected=read(R/'.runtime/handeye_current_wide_joint_20261124_a01/candidate_frozen.json');X=np.array(expected['X_tool_camera_link']);assert sha(Path(config['calibration_file']))==bundle['identity']['handeye_sha256']
for n in ['/alicia_d_driver_node','/bessica_d_hw_interface','/supervisor_camera','/alicia_supervisor_gui']:assert after['nodes'][n]['pid']==before['nodes'][n]['pid'],n
assert after['robot_description_sha256']==bundle['identity']['model_sha256']
for n in ['/move_group','/handeye_transform','/motion_gateway','/unknown_tabletop_perception','/remote_grasp6d_node','/grasp_task_node','/grasp_mode_router']:assert after['nodes'][n]['pid']!=before['nodes'][n]['pid'],n
selection=master.getParam('/grasp_mode/selection');selection_stamp=int(selection['stamp_ns']);assert selection['generation']>1 and selection_stamp>cutoff and selection['mode']=='unknown' and selection['strategy']=='observe_return'
buffer=tf2_ros.Buffer(cache_time=rospy.Duration(15));listener=tf2_ros.TransformListener(buffer)
samples={k:collections.OrderedDict() for k in ['rgb','depth','quality']};joints=[];refs=[];epochs=[];actuations=[];lock=threading.Lock();overflows=[]
topics={'rgb':'/supervisor/camera/color/image_raw','depth':'/supervisor/camera/depth/image_raw','quality':'/charuco/quality','joint':'/alicia_d/accepted_joint_states','reference':'/alicia_d/control_reference','epoch':'/alicia_d/control_reference_epoch','actuation':'/alicia_d/actuation_status'}
def cb(k,msg):
 receipt=time.time_ns()
 with lock:
  if k in samples:
   ns=json.loads(msg.data)['source_stamp_ns'] if k=='quality' else msg.header.stamp.to_nsec()
   if ns<=max(cutoff,selection_stamp):return
   samples[k][ns]=(receipt,msg)
   if len(samples[k])>64:samples[k].popitem(last=False)
  else:
   target={'joint':joints,'reference':refs,'epoch':epochs,'actuation':actuations}[k]
   if len(target)<2000:target.append((receipt,msg))
   else:overflows.append(k)
classes={'rgb':Image,'depth':Image,'quality':String,'joint':JointState,'reference':JointState,'epoch':Header,'actuation':String}
subs=[rospy.Subscriber(t,classes[k],lambda msg,k=k:cb(k,msg),queue_size=30,buff_size=2**23) for k,t in topics.items()]
start=time.time_ns();time.sleep(5)
for s in subs:s.unregister()
assert not overflows and len(joints)>=6 and refs and epochs
assert all(m.stamp.to_nsec()==control['epoch_ns'] for _,m in epochs);assert all(list(m.position)==control['reference_position'] and m.header.frame_id=='sdk_manual' for _,m in refs);assert all(m.data.startswith('CONFIRMED:') for _,m in actuations)
def transform(parent,child,stamp):return buffer.lookup_transform(parent,child,rospy.Time(*divmod(stamp,10**9)),rospy.Duration(2)).transform
def matrix(t):
 q=t.rotation;p=t.translation;T=quaternion_matrix([q.x,q.y,q.z,q.w]);T[:3,3]=[p.x,p.y,p.z];return T
accepted=sorted(set(samples['rgb'])&set(samples['depth'])&set(samples['quality']));rows=[];rejected=[]
for ns in accepted:
 receipt,msgq=samples['quality'][ns];q=readq=json.loads(msgq.data)
 if not (q.get('pose_ok') and q.get('charuco_count',0)>=35 and q.get('edge_clearance_px',0)>=20 and 0<=q.get('reprojection_rms_px',100)<=1.5):rejected.append({'stamp_ns':ns,'reason':'original image quality'});continue
 available=[m for t,m in joints if t<=receipt]
 try:
  st=accepted_stationary_window(available,now_sec=receipt*1e-9,epoch_ns=control['epoch_ns'],after_ns=max(control['epoch_ns'],joints[0][1].header.stamp.to_nsec()),duration_sec=.8,position_epsilon_rad=np.radians(.15),minimum_samples=6,maximum_age_sec=.3,maximum_gap_sec=.25)
  assert abs(ns-st['accepted_stamp_ns'])<=150000000
  pose=np.array(st['accepted_positions_rad'][:6]);C=matrix(transform('camera_link','charuco_board',ns));H=matrix(transform('base_link','camera_link',ns));T=fk(pose)@X
  assert np.max(abs(H-T))<1e-8
  rows.append(dict(stamp_ns=ns,stationary=st,q_rad=pose.tolist(),quality=q,T_camera_board=C.tolist(),T_base_camera=H.tolist(),T_base_board=(H@C).tolist(),raw_rgb_sha256=hashlib.sha256(bytes(samples['rgb'][ns][1].data)).hexdigest(),raw_depth_sha256=hashlib.sha256(bytes(samples['depth'][ns][1].data)).hexdigest()))
 except Exception as e:rejected.append({'stamp_ns':ns,'reason':type(e).__name__+': '+str(e)})
assert len(rows)>=8,'fewer than eight original-quality synchronized static readbacks'
# Keep deterministic first/last-inclusive eight samples and save exact original messages.
chosen=[rows[i] for i in np.linspace(0,len(rows)-1,8).astype(int)];save(V/'board_observations.json',dict(rows=chosen,eligible_count=len(rows),rejected=rejected,role='postdeployment static observation, not fitting or a new unseen robot pose'))
with rosbag.Bag(str(V/'evidence.bag'),'w') as bag:
 for r in chosen:
  for k in ['rgb','depth','quality']:
   receipt,msg=samples[k][r['stamp_ns']];bag.write(topics[k],msg,rospy.Time(*divmod(receipt,10**9)))
 for t,m in joints:bag.write(topics['joint'],m,rospy.Time(*divmod(t,10**9)))
 for t,m in refs:bag.write(topics['reference'],m,rospy.Time(*divmod(t,10**9)))
 for t,m in epochs:bag.write(topics['epoch'],m,rospy.Time(*divmod(t,10**9)))
qmsg=joints[-1][1];pose=np.array(qmsg.position[:6]);stamp=qmsg.header.stamp.to_nsec();H=matrix(transform('base_link','tool0',stamp));HC=matrix(transform('tool0','camera_link',stamp));np.testing.assert_allclose(H,fk(pose),atol=1e-8,rtol=0);np.testing.assert_allclose(HC,X,atol=1e-8,rtol=0)
req=GetPositionFKRequest();req.header.frame_id='base_link';req.fk_link_names=['tool0'];req.robot_state.joint_state=qmsg;res=rospy.ServiceProxy('/compute_fk',GetPositionFK)(req);assert res.error_code.val==1 and len(res.pose_stamped)==1
t=res.pose_stamped[0].pose;q=t.orientation;v=t.position;HM=quaternion_matrix([q.x,q.y,q.z,q.w]);HM[:3,3]=[v.x,v.y,v.z];np.testing.assert_allclose(HM,fk(pose),atol=1e-8,rtol=0)
ctrl=rospy.ServiceProxy('/controller_manager/list_controllers',ListControllers)();assert all(c.state=='running' for c in ctrl.controller if c.name in ['alicia_controller','hand_controller'])
import urllib.request
opener=urllib.request.build_opener(urllib.request.ProxyHandler({}))
url=master.getParam('/mujoco_digital_twin/server_url');assert url=='http://127.0.0.1:8003'
with opener.open(url+'/health',timeout=3) as r:health=json.loads(r.read())
actual=health['digital_twin'];assert actual['ok'] is True
for key,expectedvalue in [('candidate_model_sha256',bundle['identity']['model_sha256']),('candidate_handeye_sha256',bundle['identity']['handeye_sha256']),('candidate_pair_sha256',bundle['pair_sha256']),('model_xml_sha256',bundle['simulation_model_sha256'])]:assert actual[key]==expectedvalue,key
remote=master.getParam('/grasp_6d/remote/server_url')
with opener.open(remote+'/health',timeout=3) as r:remotehealth=json.loads(r.read())
assert remote==before['parameters']['/grasp_6d/remote/server_url'] and remotehealth.get('protocol_version')==3
coords=np.array([(np.array(r['T_base_board'])@np.array([.09,.0675,0.,1.]))[:3] for r in chosen]);scatter=np.linalg.norm(coords-coords.mean(axis=0),axis=1)*1000
report=dict(status='online_pair_static_readback_passed',pair=bundle['identity'],pair_sha256=bundle['pair_sha256'],switch_cutoff_ns=cutoff,selection=selection,first_new_source_ns=chosen[0]['stamp_ns'],last_new_source_ns=chosen[-1]['stamp_ns'],retained_pids={n:after['nodes'][n]['pid'] for n in ['/alicia_d_driver_node','/bessica_d_hw_interface','/supervisor_camera','/alicia_supervisor_gui']},driver_epoch_unchanged=True,SDK_reference_unchanged=True,controllers=[{'name':c.name,'state':c.state} for c in ctrl.controller],tf_fk_max_abs_error=float(np.max(abs(H-fk(pose)))),moveit_fk_max_abs_error=float(np.max(abs(HM-fk(pose)))),handeye_matrix_max_abs_error=float(np.max(abs(HC-X))),eligible_current_static_frames=len(rows),saved_current_static_frames=8,board_centre_scatter_max_mm=float(max(scatter)),board_static_scope='Same stationary view after loading; not large-view online motion or TCP accuracy/grasp validation',simulation_health=health,remote_inference_health=remotehealth,old_start_attempt_failure_preserved=str(OUT/'FAILURE.json'),physical_motion_requested=False,firmware_or_controller_zero_changed=False,source_files={str(p):sha(p) for p in [Path(__file__),source,Path(config['calibration_file']),V/'evidence.bag',V/'board_observations.json']})
save(V/'runtime_verification.json',report);save(OUT/'ONLINE_READBACK.json',dict(path=str(V/'runtime_verification.json'),sha256=sha(V/'runtime_verification.json'),status=report['status']))
(V/'tf_frames.yaml').write_text(buffer.all_frames_as_yaml());save(V/'handeye.runtime.json',config)
print('PASS online TF/FK/MoveIt/hand-eye/simulation pair; 8 raw RGB-D observations; SDK reference and driver epoch unchanged')
print(json.dumps({k:report[k] for k in ['tf_fk_max_abs_error','moveit_fk_max_abs_error','handeye_matrix_max_abs_error','eligible_current_static_frames','board_centre_scatter_max_mm','retained_pids']}))
