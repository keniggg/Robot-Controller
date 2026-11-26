"""Apply the approved pair while idle; retain driver/HW/controllers/camera and their references."""
import os,sys,json,hashlib,signal,socket,time,subprocess,shutil,xmlrpc.client
from pathlib import Path
socket.setdefaulttimeout(3)
import numpy as np,yaml,rosgraph,rospy
from std_msgs.msg import String,Header
from sensor_msgs.msg import JointState
from actionlib_msgs.msg import GoalStatusArray
from moveit_msgs.srv import GetPlanningScene,GetPlanningSceneRequest
from controller_manager_msgs.srv import ListControllers
R=Path('/home/zhuyupei/alicia_wa_full');W=R/'.worktrees/protocol-v3-upgrade';P=Path(__file__).resolve().parent
B=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/handeye_pair_deployment_20261124_a01_before');OUT=B.parent/'handeye_pair_deployment_20261124_a01'
read=lambda p:json.loads(Path(p).read_text());sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
bundle=read(P/'BUNDLE.json');D=Path(bundle['pair_dir']);S=Path(bundle['simulation_dir']);before=read(B/'inventory.json');OUT.mkdir();(OUT/'ros').mkdir();os.environ['ROS_LOG_DIR']=str(OUT/'ros')
def save(p,d):
 with Path(p).open('x') as f:json.dump(d,f,indent=2,ensure_ascii=False,allow_nan=False)
events=[];paused=None;stage='preflight';changed=False
def event(kind,**kw):events.append(dict(event=kind,wall_ns=time.time_ns(),monotonic_ns=time.monotonic_ns(),**kw))
def pid_of(name):
 uri=master.lookupNode(name);code,msg,pid=xmlrpc.client.ServerProxy(uri).getPid('/approved_pair_switch');assert code==1;return pid
def alive(pid):
 try:os.kill(pid,0);return True
 except ProcessLookupError:return False
def shutdown(name):
 old=before['nodes'][name];assert pid_of(name)==old['pid'];uri=master.lookupNode(name);ret=xmlrpc.client.ServerProxy(uri).shutdown('/approved_pair_switch','Approved current-assembly model/hand-eye refresh while idle');event('shutdown_model_consumer',node=name,pid=old['pid'],response=ret)
 for _ in range(50):
  if not alive(old['pid']):return
  time.sleep(.1)
 raise RuntimeError('old model consumer did not exit: '+name)
def atomic(path,data):
 p=Path(path);tmp=p.with_name(p.name+'.current_pair_new');assert not tmp.exists();mode=p.stat().st_mode&0o777
 with tmp.open('xb') as f:f.write(data)
 os.chmod(tmp,mode);os.replace(tmp,p)
master=rosgraph.Master('/approved_pair_switch')
rospy.init_node('approved_current_pair_switch',anonymous=True,disable_signals=True)
try:
 for p,h in bundle['files'].items():assert sha(p)==h,p
 assert hashlib.sha256(master.getParam('/robot_description').encode()).hexdigest()==before['robot_description_sha256']
 for n in ['/alicia_d_driver_node','/bessica_d_hw_interface','/supervisor_camera','/motion_gateway','/robot_state_publisher']:assert pid_of(n)==before['nodes'][n]['pid'],n
 state=json.loads(rospy.wait_for_message('/grasp_mode/status',String,timeout=4).data);assert state.get('active') is False and state.get('start_reserved') is False and not state.get('pending'),state
 for topic in ['/alicia_controller/follow_joint_trajectory/status','/hand_controller/follow_joint_trajectory/status']:
  status=rospy.wait_for_message(topic,GoalStatusArray,timeout=4);assert not any(s.status in [0,1,6,7] for s in status.status_list),topic
 act=rospy.wait_for_message('/alicia_d/actuation_status',String,timeout=4).data;assert act.startswith('CONFIRMED:'),act
 ref=rospy.wait_for_message('/alicia_d/control_reference',JointState,timeout=4);epoch=rospy.wait_for_message('/alicia_d/control_reference_epoch',Header,timeout=4);accepted=rospy.wait_for_message('/alicia_d/accepted_joint_states',JointState,timeout=4)
 assert ref.header.frame_id=='sdk_manual';ctrl=rospy.ServiceProxy('/controller_manager/list_controllers',ListControllers)();assert all(c.state=='running' for c in ctrl.controller if c.name in ['alicia_controller','hand_controller'])
 req=GetPlanningSceneRequest();req.components.components=2047;scene=rospy.ServiceProxy('/get_planning_scene',GetPlanningScene)(req).scene
 import io
 s=io.BytesIO();scene.serialize(s);(OUT/'planning_scene.before_full.rosmsg').write_bytes(s.getvalue())
 assert not scene.world.collision_objects and not scene.robot_state.attached_collision_objects and not scene.world.octomap.octomap.data,'nonempty scene requires explicit coordinate provenance; no deletion performed'
 oldparams={k:master.getParam(k) for k in ['/robot_description','/handeye','/mujoco_digital_twin/server_url','/grasp_6d/remote/gate_audit_output_path','/mujoco_digital_twin/audit_output_path']};save(OUT/'parameters.before.json',oldparams)
 save(OUT/'control_reference.before.json',dict(driver_pid=before['nodes']['/alicia_d_driver_node']['pid'],hardware_pid=before['nodes']['/bessica_d_hw_interface']['pid'],camera_pid=before['nodes']['/supervisor_camera']['pid'],epoch_ns=epoch.stamp.to_nsec(),reference_name=list(ref.name),reference_position=list(ref.position),reference_frame_id=ref.header.frame_id,accepted_position=list(accepted.position),actuation_status=act))
 selector=W/'.runtime/full_startup_candidate/candidate_pair_and_simulation.launch';startup=W/'.runtime/start_full_latest_gen36_20261016.sh';files={}
 for p in [selector,startup]:
  dest=OUT/'persistent_backups'/p.relative_to(W);dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,dest);assert sha(dest)==sha(p);files[str(p)]=dict(backup=str(dest),before_sha256=sha(p),mode=p.stat().st_mode&0o777)
 selector_bytes=('<launch>\n  <!-- Approved current-assembly URDF and hand-eye must remain paired. -->\n  <include file="'+str(D/'pair_parameters.launch')+'"/>\n  <param name="/mujoco_digital_twin/server_url" value="http://127.0.0.1:8003"/>\n</launch>\n').encode()
 st=startup.read_text();needle='exec roslaunch --skip-log-check .runtime/full_latest_gen36_single_observation_20261016.launch';assert st.count(needle)==1 and 'alicia-current-assembly-simulation-20261124' not in st
 st=st.replace(needle,'systemctl --user start alicia-current-assembly-simulation-20261124.service\n'+needle)
 launch=OUT/'reload_model_consumers.launch';launchtext='''<launch>
 <include file="'''+str(W/'src/real-arm/alicia_d_moveit/launch/move_group.launch')+'''">
  <arg name="load_robot_description" value="false"/>
 </include>
 <node pkg="alicia_flexible_grasp_supervisor" type="handeye_transform_node.py" name="handeye_transform" output="screen"/>
 <node pkg="alicia_flexible_grasp_supervisor" type="perception_node.py" name="perception_node" output="screen">
'''
 for topic in ['object','object_mask','object_pose_camera','object_pose_base','object_detected','raw_object_detected','detector_status']:launchtext+='  <remap from="/perception/'+topic+'" to="/perception/carton/'+topic+'"/>\n'
 launchtext+=' </node>\n <include file="'+str(W/'src/alicia_grasp_modes/launch/perception_modes.launch')+'">\n <arg name="initial_mode" value="unknown"/><arg name="initial_strategy" value="observe_return"/><arg name="start_carton" value="false"/>\n </include>\n</launch>\n'
 launch.write_text(launchtext)
 runner=OUT/'run_model_consumers.sh';runner.write_text('#!/bin/bash\nset -e\ncd '+str(W)+'\nsource /opt/ros/noetic/setup.bash\nsource devel/setup.bash\nexport PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1\nexec roslaunch --skip-log-check '+str(launch)+'\n')
 save(OUT/'SWITCH_PLAN.json',dict(user_approval='批准，并且使用新手眼＋配套运动学修正',pair=bundle['identity'],pair_sha256=bundle['pair_sha256'],new_simulation_url='http://127.0.0.1:8003',persistent_files=files,model_consumers_launch=str(launch),driver_HW_controllers_camera_retained=True,no_motion_requested=True))
 stage='close_old_model_consumers'
 for name in ['/grasp_mode_router','/grasp_task_node','/remote_grasp6d_node','/unknown_tabletop_perception','/perception_node','/move_group','/handeye_transform']:shutdown(name)
 gateway=before['nodes']['/motion_gateway']['pid'];assert pid_of('/motion_gateway')==gateway;os.kill(gateway,signal.SIGSTOP);paused=gateway;event('pause_idle_planning_gateway',pid=gateway)
 stage='install_pair'
 for p,row in files.items():assert sha(p)==row['before_sha256'],p
 atomic(selector,selector_bytes);atomic(startup,st.encode());changed=True
 master.setParam('/robot_description',(D/'current_assembly_effective78.urdf').read_text());master.setParam('/handeye',yaml.safe_load((D/'handeye_config.yaml').read_text())['handeye']);master.setParam('/mujoco_digital_twin/server_url','http://127.0.0.1:8003')
 master.setParam('/grasp_6d/remote/gate_audit_output_path',str(OUT/'planning_audits/grasp6d_gate_audit_latest.json'));master.setParam('/mujoco_digital_twin/audit_output_path',str(OUT/'planning_audits/grasp6d_mujoco_audit_latest.json'))
 cutoff=time.time_ns();master.setParam('/calibration/current_assembly_binding',dict(model_sha256=bundle['identity']['model_sha256'],handeye_sha256=bundle['identity']['handeye_sha256'],pair_sha256=bundle['pair_sha256'],source_cutoff_ns=str(cutoff),approval='2026-11-23 current user approval'))
 event('pair_installed',source_cutoff_ns=cutoff,model_sha256=hashlib.sha256(master.getParam('/robot_description').encode()).hexdigest())
 shutdown('/robot_state_publisher')
 stage='refresh_gateway';os.kill(gateway,signal.SIGTERM);os.kill(gateway,signal.SIGCONT);paused=None;event('replace_planning_gateway',old_pid=gateway)
 stage='launch_new_model_consumers'
 command=['systemd-run','--user','--unit=alicia-current-assembly-model-consumers-20261124','--property=Restart=no','--working-directory='+str(W),'--setenv=ROS_LOG_DIR='+str(OUT/'ros'),'--setenv=ALICIA_SESSION_LOG_DIR='+str(OUT),'/bin/bash',str(runner)]
 completed=subprocess.run(command,capture_output=True,text=True);save(OUT/'model_consumers_start.json',dict(command=command,exit_code=completed.returncode,stdout=completed.stdout,stderr=completed.stderr));assert completed.returncode==0,completed.stderr
 for p,row in files.items():row['after_sha256']=sha(p)
 save(OUT/'persistent_files.json',files);save(OUT/'SWITCH_COMPLETED.json',dict(status='pair_installed_consumers_start_requested_pending_readback',source_cutoff_ns=cutoff,wall_ns=time.time_ns(),physical_commands=0,safety_parameters_changed=False,driver_restarted=False,controller_reloaded=False,formal_business_source_changed=False))
 print('SWITCHED',OUT,'pending independent readback',flush=True)
except BaseException as e:
 save(OUT/'FAILURE.json',dict(stage=stage,error_type=type(e).__name__,reason=str(e),persistent_configuration_written=changed,events=events,physical_commands=0));raise
finally:
 if paused:
  os.kill(paused,signal.SIGCONT);event('resume_idle_gateway_after_failure',pid=paused)
 save(OUT/'events.json',events)
