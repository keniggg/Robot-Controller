"""Continue the approved switch after independently observed orderly old-consumer exit."""
import os,sys,json,hashlib,signal,socket,time,subprocess,xmlrpc.client
from pathlib import Path
import numpy as np,yaml,rosgraph,rospy
from std_msgs.msg import String,Header
from sensor_msgs.msg import JointState
from actionlib_msgs.msg import GoalStatusArray
socket.setdefaulttimeout(3)
R=Path('/home/zhuyupei/alicia_wa_full');W=R/'.worktrees/protocol-v3-upgrade';P=Path(__file__).resolve().parent;B=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/handeye_pair_deployment_20261124_a01_before');OUT=B.parent/'handeye_pair_deployment_20261124_a01'
read=lambda p:json.loads(Path(p).read_text());sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest();bundle=read(P/'BUNDLE.json');plan=read(OUT/'SWITCH_PLAN.json');before=read(B/'inventory.json');D=Path(bundle['pair_dir']);old=read(OUT/'control_reference.before.json')
os.environ['ROS_LOG_DIR']=str(OUT/'ros');rospy.init_node('approved_pair_switch_continuation',anonymous=True,disable_signals=True);master=rosgraph.Master('/approved_pair_switch_continuation');events=[];paused=None;stage='verify_previous_exit'
def save(p,d):
 with Path(p).open('x') as f:json.dump(d,f,indent=2,ensure_ascii=False,allow_nan=False)
def event(kind,**kw):events.append(dict(event=kind,wall_ns=time.time_ns(),monotonic_ns=time.monotonic_ns(),**kw))
def alive(pid):
 try:os.kill(pid,0);return True
 except ProcessLookupError:return False
def pid_of(n):return xmlrpc.client.ServerProxy(master.lookupNode(n)).getPid('/approved_pair_switch_continuation')[2]
def shutdown(n):
 pid=before['nodes'][n]['pid'];assert pid_of(n)==pid;ret=xmlrpc.client.ServerProxy(master.lookupNode(n)).shutdown('/approved_pair_switch_continuation','Approved paired model refresh; no hardware restart');event('shutdown_model_consumer',node=n,pid=pid,response=ret)
 for _ in range(150):
  if not alive(pid):return
  time.sleep(.1)
 raise RuntimeError('model consumer exit not confirmed: '+n)
def atomic(p,data):
 p=Path(p);tmp=p.with_name(p.name+'.current_pair_new');assert not tmp.exists();mode=p.stat().st_mode&0o777
 with tmp.open('xb') as f:f.write(data)
 os.chmod(tmp,mode);os.replace(tmp,p)
try:
 failure=read(OUT/'FAILURE.json');assert failure['stage']=='close_old_model_consumers' and failure['persistent_configuration_written'] is False
 assert not (OUT/'SWITCH_COMPLETED.json').exists() and not (OUT/'CONTINUATION_CONSUMED.json').exists()
 for name in ['/grasp_mode_router','/grasp_task_node','/remote_grasp6d_node','/unknown_tabletop_perception','/perception_node']:assert not alive(before['nodes'][name]['pid']),name
 assert '/grasp/start' not in {s for s,n in master.getSystemState()[2]}
 assert hashlib.sha256(master.getParam('/robot_description').encode()).hexdigest()==before['robot_description_sha256']
 for p,row in plan['persistent_files'].items():assert sha(p)==row['before_sha256']
 for p,h in bundle['files'].items():assert sha(p)==h,p
 for n in ['/alicia_d_driver_node','/bessica_d_hw_interface','/supervisor_camera']:assert pid_of(n)==before['nodes'][n]['pid']
 ref=rospy.wait_for_message('/alicia_d/control_reference',JointState,timeout=4);epoch=rospy.wait_for_message('/alicia_d/control_reference_epoch',Header,timeout=4);act=rospy.wait_for_message('/alicia_d/actuation_status',String,timeout=4).data
 assert list(ref.position)==old['reference_position'] and ref.header.frame_id==old['reference_frame_id'] and epoch.stamp.to_nsec()==old['epoch_ns'] and act.startswith('CONFIRMED:')
 for topic in ['/alicia_controller/follow_joint_trajectory/status','/hand_controller/follow_joint_trajectory/status']:assert not any(s.status in [0,1,6,7] for s in rospy.wait_for_message(topic,GoalStatusArray,timeout=4).status_list)
 save(OUT/'CONTINUATION_CONSUMED.json',dict(reason='Old perception process completed its requested orderly shutdown after the first five-second observation bound. Exit independently confirmed; no retry of shutdown or model modification occurred.',first_failure_sha256=sha(OUT/'FAILURE.json'),time_ns=time.time_ns(),physical_commands=0))
 stage='remaining_model_consumers'
 for n in ['/move_group','/handeye_transform']:shutdown(n)
 gateway=before['nodes']['/motion_gateway']['pid'];assert pid_of('/motion_gateway')==gateway;os.kill(gateway,signal.SIGSTOP);paused=gateway;event('pause_idle_planning_gateway',pid=gateway)
 stage='install_pair'
 selector=W/'.runtime/full_startup_candidate/candidate_pair_and_simulation.launch';startup=W/'.runtime/start_full_latest_gen36_20261016.sh'
 atomic(selector,('<launch>\n  <!-- Approved current-assembly pair; original artifacts retained for rollback. -->\n  <include file="'+str(D/'pair_parameters.launch')+'"/>\n  <param name="/mujoco_digital_twin/server_url" value="http://127.0.0.1:8003"/>\n</launch>\n').encode())
 st=Path(plan['persistent_files'][str(startup)]['backup']).read_text();needle='exec roslaunch --skip-log-check .runtime/full_latest_gen36_single_observation_20261016.launch';assert st.count(needle)==1;atomic(startup,st.replace(needle,'systemctl --user start alicia-current-assembly-simulation-20261124.service\n'+needle).encode())
 master.setParam('/robot_description',(D/'current_assembly_effective78.urdf').read_text());master.setParam('/handeye',yaml.safe_load((D/'handeye_config.yaml').read_text())['handeye']);master.setParam('/mujoco_digital_twin/server_url','http://127.0.0.1:8003');master.setParam('/grasp_6d/remote/gate_audit_output_path',str(OUT/'planning_audits/grasp6d_gate_audit_latest.json'));master.setParam('/mujoco_digital_twin/audit_output_path',str(OUT/'planning_audits/grasp6d_mujoco_audit_latest.json'))
 cutoff=time.time_ns();master.setParam('/calibration/current_assembly_binding',dict(model_sha256=bundle['identity']['model_sha256'],handeye_sha256=bundle['identity']['handeye_sha256'],pair_sha256=bundle['pair_sha256'],source_cutoff_ns=str(cutoff),approval='2026-11-23 current user approval'));event('pair_installed',source_cutoff_ns=cutoff)
 shutdown('/robot_state_publisher');os.kill(gateway,signal.SIGTERM);os.kill(gateway,signal.SIGCONT);paused=None;event('replace_planning_gateway',old_pid=gateway)
 stage='launch_new_model_consumers'
 cmd=['systemd-run','--user','--unit=alicia-current-assembly-model-consumers-20261124','--property=Restart=no','--working-directory='+str(W),'--setenv=ROS_LOG_DIR='+str(OUT/'ros'),'--setenv=ALICIA_SESSION_LOG_DIR='+str(OUT),'/bin/bash',str(OUT/'run_model_consumers.sh')]
 c=subprocess.run(cmd,capture_output=True,text=True);save(OUT/'model_consumers_start.json',dict(command=cmd,exit_code=c.returncode,stdout=c.stdout,stderr=c.stderr));assert c.returncode==0,c.stderr
 files=plan['persistent_files']
 for p,row in files.items():row['after_sha256']=sha(p)
 save(OUT/'persistent_files.json',files);save(OUT/'SWITCH_COMPLETED.json',dict(status='pair_installed_consumers_start_requested_pending_readback',source_cutoff_ns=cutoff,wall_ns=time.time_ns(),physical_commands=0,safety_parameters_changed=False,driver_restarted=False,controller_reloaded=False,formal_business_source_changed=False))
 print('SWITCHED',OUT,'awaiting independent readback',flush=True)
except BaseException as e:save(OUT/'CONTINUATION_FAILURE.json',dict(stage=stage,reason=str(e),events=events,physical_commands=0));raise
finally:
 if paused:os.kill(paused,signal.SIGCONT);event('resume_idle_gateway_after_failure',pid=paused)
 save(OUT/'events.continued.json',events)
