import hashlib,json,os,subprocess,sys,time,xmlrpc.client
from pathlib import Path
import rospy,rosgraph
from std_msgs.msg import Bool,Header,String
from sensor_msgs.msg import JointState
from alicia_d_driver.msg import PhysicalReferenceState
from alicia_flexible_grasp_supervisor.msg import GraspState
from actionlib_msgs.msg import GoalStatusArray
s=Path(__file__).resolve().parent;p=json.loads((s/'plan.json').read_text());w=Path(p['worktree']);out=Path(json.loads((s/'output.json').read_text())['output']);sys.path.insert(0,str(w/'tools'));from experiment_storage import select
storage=select('ssd',config_path=w/'.runtime/experiment_storage.json');storage.validate(out)
assert not (out/'grasp_dispatch.json').exists(),'single attempt already reserved'
sha=lambda f:hashlib.sha256(Path(f).read_bytes()).hexdigest()
prior=json.loads(Path(p['previous_inventory']).read_text())
reload=json.loads(Path(p['previous_reload']).read_text())
for relative,digest in prior['first_side_files_sha256'].items():
 assert sha(w/relative)==digest
perception=Path(prior['node_reload_receipt']).parent/'SOURCE_LANDED.json'
handoff=json.loads(perception.read_text())
assert sha(handoff['target'])==handoff['after_sha256']==prior['handoff_source_sha256']
quiesce=json.loads(Path(p['previous_source']).read_text())
assert sha(quiesce['target'])==quiesce['after_sha256']==reload['resolved_import_sha256']
assert reload['fresh_gateway_pid_wrapped']
assert sha(s/'run_once.py')==p['runner_sha256']
assert sha(s/'trace_quiesce_readonly.py')==p['trace_sha256']
rospy.init_node('approved_single_view_grasp_dispatch',anonymous=True,disable_rosout=True);master=rosgraph.Master(rospy.get_name())
epoch=rospy.wait_for_message('/alicia_d/control_reference_epoch',Header,timeout=3).stamp.to_nsec();act=rospy.wait_for_message('/alicia_d/actuation_status',String,timeout=3)
assert act._connection_header.get('callerid')=='/alicia_d_driver_node' and act.data.startswith('CONFIRMED:'),'current measured response missing: '+act.data
manual=rospy.wait_for_message('/gui/joint_direct_mode',Bool,timeout=3);task=rospy.wait_for_message('/grasp/state',GraspState,timeout=3)
assert manual.data and manual._connection_header.get('callerid')=='/alicia_supervisor_gui' and rospy.get_param('/gui/joint_direct_mode') is True
assert not task.active and task._connection_header.get('callerid')=='/grasp_task_node'
joint=rospy.wait_for_message('/alicia_d/accepted_joint_states',JointState,timeout=3);assert joint.header.frame_id=='sdk_measured' and 0<=rospy.Time.now().to_nsec()-joint.header.stamp.to_nsec()<=200_000_000
for topic in ['/alicia_d/physical_reference_state','/bessica_d_hw_interface/physical_reference_state']:
 state=rospy.wait_for_message(topic,PhysicalReferenceState,timeout=3);assert state.phase==0 and not state.output_gated and state.epoch_ns==epoch
for topic in ['/alicia_controller/follow_joint_trajectory/status','/hand_controller/follow_joint_trajectory/status']:
 state=rospy.wait_for_message(topic,GoalStatusArray,timeout=3);assert not any(g.status in (0,1,6,7) for g in state.status_list)
assert rospy.get_param('/grasp/unknown_observe_return_max_observations')==1 and epoch==reload['epoch_ns']
names=list(prior['nodes']);inventory={}
for name in names:
 uri=master.lookupNode(name);code,_,pid=xmlrpc.client.ServerProxy(uri).getPid(rospy.get_name());assert code==1
 proc=Path('/proc')/str(pid);inventory[name]=dict(pid=pid,node_uri=uri,start_ticks=proc.joinpath('stat').read_text().rsplit(')',1)[1].split()[19])
for name,row in {**reload['preserved'],**reload['new']}.items():assert inventory[name]['pid']==row['pid'] and inventory[name]['start_ticks']==row['start_ticks'],'node drift: '+name
assert sha(p['speed_receipt']) == p['speed_receipt_sha256']
speed_receipt=json.loads(Path(p['speed_receipt']).read_text())
assert speed_receipt['target']==p['speed_key'] and speed_receipt['verified_readback']==p['expected_speed_rad_s']
for name,expected_pid in speed_receipt['pids'].items():
 assert inventory[name]['pid']==expected_pid,'driver or gateway changed since speed adjustment'
current_speed=rospy.get_param(p['speed_key'])
assert type(current_speed) is float and current_speed==p['expected_speed_rad_s'],'reduced speed parameter changed'
speed=dict(parameter=p['speed_key'],value_rad_s=current_speed,receipt=p['speed_receipt'])
out.mkdir(exist_ok=False)
for file in ('dispatch_once.py','run_once.py','trace_quiesce_readonly.py','plan.json'):
 with (out/file).open('xb') as f:f.write((s/file).read_bytes())
binding=out/'current_runtime_binding.json'
with binding.open('x') as f:json.dump(dict(nodes=inventory,parameters={k:rospy.get_param(k) for k in ['/grasp_6d/remote/server_url','/mujoco_digital_twin/server_url']},control_epoch_ns=epoch,selection=rospy.get_param('/grasp_mode/selection'),handoff_source_sha256=handoff['after_sha256'],first_side_source_manifest=prior['first_side_source_manifest'],first_side_files_sha256=prior['first_side_files_sha256'],quiesce_client_sha256=quiesce['after_sha256'],node_reload_receipt=p['previous_reload'],speed=speed,current_instruction=p['user_instruction']),f,indent=2,ensure_ascii=False);f.write('\n')
with (out/'current_alignment_and_response.json').open('x') as f:json.dump(dict(user_instruction=p['user_instruction'],actuation_status=act.data,epoch_ns=epoch,accepted_stamp_ns=joint.header.stamp.to_nsec(),joint_positions=list(joint.position),grasp_attempts_authorized=1,observed_unix_ns=time.time_ns()),f,indent=2,ensure_ascii=False);f.write('\n')
unit=p['run_id'].replace('_','-')+'-grasp-once'
argv=['systemd-run','--user','--unit='+unit,'--property=Type=exec','--property=Restart=no','--property=WorkingDirectory='+str(w),'--property=StandardOutput=append:'+str(out/'grasp_launcher.log'),'--property=StandardError=append:'+str(out/'grasp_launcher.log'),'--setenv=ROS_MASTER_URI=http://localhost:11311','--setenv=PYTHONNOUSERSITE=1','--setenv=PYTHONDONTWRITEBYTECODE=1','--setenv=OPENBLAS_NUM_THREADS=1','--setenv=OMP_NUM_THREADS=1','--setenv=GRASP_RESTART_BINDING='+str(binding),'--setenv=ROS_LOG_DIR='+str(out/'grasp_launch_ros'),'/bin/bash','-c','source ./devel/setup.bash && exec "$@"','grasp-once','/usr/bin/python3','-sB','-u',str(w/'tools/run_recorded_grasp.py'),'--storage-backend','ssd','--duration','600','--','/usr/bin/python3','-sB','-u',str(s/'run_once.py')]
with (out/'grasp_dispatch.json').open('x') as f:json.dump(dict(state='reserved',unit=unit,argv=argv,authorized_attempts=1,runner_sha256=p['runner_sha256'],trace_sha256=p['trace_sha256'],binding_sha256=sha(binding)),f,indent=2)
r=subprocess.run(argv,capture_output=True,text=True,timeout=15)
with (out/'grasp_dispatch_result.json').open('x') as f:json.dump(dict(unit=unit,returncode=r.returncode,stdout=r.stdout,stderr=r.stderr),f,indent=2)
print(json.dumps(dict(output=str(out),unit=unit,exit_code=r.returncode,actuation=act.data),ensure_ascii=False));sys.exit(r.returncode)
