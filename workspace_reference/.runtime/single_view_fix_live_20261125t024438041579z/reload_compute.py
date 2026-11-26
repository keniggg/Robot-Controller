import hashlib,json,os,subprocess,sys,time,xmlrpc.client
from pathlib import Path
import rospy,rosgraph
from std_msgs.msg import Bool,String
from alicia_flexible_grasp_supervisor.msg import GraspState
s=Path(__file__).resolve().parent;p=json.loads((s/'plan.json').read_text());w=Path(p['worktree']);out=Path(json.loads((s/'output.json').read_text())['output']);sys.path.insert(0,str(w/'tools'));from experiment_storage import select
select('ssd',config_path=w/'.runtime/experiment_storage.json').validate(out)
assert json.loads((out/'SOURCE_LANDED.json').read_text())['all_five_hashes_match']
rospy.init_node('approved_first_side_compute_reload',anonymous=True,disable_rosout=True);master=rosgraph.Master(rospy.get_name())
class Transport(xmlrpc.client.Transport):
 def make_connection(self,host):
  c=super().make_connection(host);c.timeout=3.;return c
def save(n,v):
 with (out/n).open('x') as f:json.dump(v,f,indent=2,ensure_ascii=False);f.write('\n')
def node(n):
 uri=master.lookupNode(n);c,_,pid=xmlrpc.client.ServerProxy(uri,transport=Transport()).getPid(rospy.get_name());assert c==1
 proc=Path('/proc')/str(pid);return dict(name=n,pid=pid,node_uri=uri,start_ticks=proc.joinpath('stat').read_text().rsplit(')',1)[1].split()[19],argv=[a.decode() for a in proc.joinpath('cmdline').read_bytes().split(b'\0') if a],cwd=str(proc.joinpath('cwd').resolve()))
manual=rospy.wait_for_message('/gui/joint_direct_mode',Bool,timeout=3);task=rospy.wait_for_message('/grasp/state',GraspState,timeout=3)
assert manual.data and rospy.get_param('/gui/joint_direct_mode') is True and not task.active
names=['/remote_grasp6d_node','/grasp_task_node'];preserve_names=['/alicia_d_driver_node','/bessica_d_hw_interface','/motion_gateway','/alicia_supervisor_gui','/supervisor_camera','/move_group','/grasp_mode_router']
old={n:node(n) for n in names};preserved={n:node(n) for n in preserve_names};config={k:rospy.get_param(k) for k in ['/grasp','/handeye','/robot_description','/mujoco_digital_twin/server_url','/grasp_6d/remote/server_url']}
spec={}
for name,row in old.items():
 directory=out/('compute_'+name[1:]);directory.mkdir(exist_ok=False)
 env=dict(v.split('=',1) for v in (Path('/proc')/str(row['pid'])/'environ').read_bytes().decode().split('\0') if '=' in v);env.update(PYTHONNOUSERSITE='1',PYTHONDONTWRITEBYTECODE='1',ROS_LOG_DIR=str(directory/'ros'),ALICIA_SESSION_LOG_DIR=str(out))
 args=[a if not a.startswith('__log:=') else '__log:='+str(directory/'node.log') for a in row['argv']]
 spec[name]=dict(argv=args,cwd=row['cwd'],env=env,output=str(directory/'console.log'))
spec_path=out/'.private-compute-spec.json';fd=os.open(spec_path,os.O_WRONLY|os.O_CREAT|os.O_EXCL,0o600)
with os.fdopen(fd,'w') as f:json.dump(spec,f)
save('RELOAD_STARTED.json',dict(old=old,preserved=preserved,parameters_sha256={k:hashlib.sha256(json.dumps(v,sort_keys=True).encode()).hexdigest() for k,v in config.items()},source_receipt=str(out/'SOURCE_LANDED.json'),no_control_restart=True))
for name in names:
 assert node(name)==old[name]
 code,_,_=xmlrpc.client.ServerProxy(old[name]['node_uri'],transport=Transport()).shutdown(rospy.get_name(),'user approved first-side exploration fix; idle compute reload only');assert code==1
 for i in range(150):
  proc=Path('/proc')/str(old[name]['pid'])
  if not proc.exists():break
  time.sleep(.05)
 else:raise RuntimeError('normal compute process did not exit; no force')
group=Path('/home/zhuyupei/alicia_wa_full/.runtime/handeye30_20261124t114925090095z/consumer_group.py');unit=p['run_id'].replace('_','-')+'-compute'
command=['systemd-run','--user','--unit='+unit,'--property=Type=exec','--property=Restart=no','--property=WorkingDirectory='+str(w),'--property=StandardOutput=append:'+str(out/'compute_group.log'),'--property=StandardError=append:'+str(out/'compute_group.log'),'/usr/bin/python3','-sB',str(group),str(spec_path)]
r=subprocess.run(command,capture_output=True,text=True,timeout=15);save('compute_dispatch.json',dict(command=command,returncode=r.returncode,stdout=r.stdout,stderr=r.stderr));assert r.returncode==0
new={};deadline=time.monotonic()+35
while time.monotonic()<deadline:
 try:
  new={n:node(n) for n in names}
  if all(new[n]['pid']!=old[n]['pid'] for n in names):break
 except Exception:pass
 time.sleep(.2)
assert set(new)==set(names) and all(new[n]['pid']!=old[n]['pid'] for n in names)
for name,row in preserved.items():assert node(name)==row,'hardware/gui process changed: '+name
for key,value in config.items():assert rospy.get_param(key)==value,'configuration changed: '+key
msg=rospy.wait_for_message('/grasp/state',GraspState,timeout=5);assert not msg.active and msg._connection_header.get('callerid')=='/grasp_task_node'
act=rospy.wait_for_message('/alicia_d/actuation_status',String,timeout=3)
save('RELOAD_COMPLETED.json',dict(status='two_compute_nodes_reloaded',new=new,preserved=preserved,unit=unit,parameters_unchanged=True,max_observations=1,task_idle=True,actuation_status=act.data,grasp_started=False,timestamp_ns=time.time_ns()))
print(json.dumps(dict(status='compute_reload_complete',new_pids={k:v['pid'] for k,v in new.items()},actuation_status=act.data,output=str(out)),ensure_ascii=False))
