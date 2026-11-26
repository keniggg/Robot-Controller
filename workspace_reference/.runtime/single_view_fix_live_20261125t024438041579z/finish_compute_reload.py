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
before=json.loads((out/'RELOAD_STARTED.json').read_text());old=before['old'];preserved=before['preserved'];names=list(old)
assert not (Path('/proc')/str(old['/remote_grasp6d_node']['pid'])).exists(),'old remote still alive; no duplicate startup'
current=node('/grasp_task_node');assert current==old['/grasp_task_node']
manual=rospy.wait_for_message('/gui/joint_direct_mode',Bool,timeout=3);task=rospy.wait_for_message('/grasp/state',GraspState,timeout=3);assert manual.data and not task.active
reconcile=dict(prior_error='ConnectionRefusedError during normal compute shutdown',remote_old_pid_absent=True,task_original_still_alive=True,task_shutdown={})
try:
 c,msg,v=xmlrpc.client.ServerProxy(current['node_uri'],transport=Transport()).shutdown(rospy.get_name(),'finish approved idle computation reload');reconcile['task_shutdown']=dict(code=c,message=msg,result=v)
except Exception as exc:reconcile['task_shutdown']=dict(error=repr(exc))
for name,row in old.items():
 end=time.monotonic()+12
 while (Path('/proc')/str(row['pid'])).exists() and time.monotonic()<end:time.sleep(.05)
 assert not (Path('/proc')/str(row['pid'])).exists(),'old compute still alive; stop instead of force'
save('reload_shutdown_reconciled.json',reconcile)
group=Path('/home/zhuyupei/alicia_wa_full/.runtime/handeye30_20261124t114925090095z/consumer_group.py');unit=p['run_id'].replace('_','-')+'-compute';spec_path=out/'.private-compute-spec.json'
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
for name,row in preserved.items():assert node(name)==row,'preserved process changed: '+name
hashes=before['parameters_sha256']
for key,value in hashes.items():assert hashlib.sha256(json.dumps(rospy.get_param(key),sort_keys=True).encode()).hexdigest()==value,'configuration changed: '+key
msg=rospy.wait_for_message('/grasp/state',GraspState,timeout=5);assert not msg.active and msg._connection_header.get('callerid')=='/grasp_task_node'
act=rospy.wait_for_message('/alicia_d/actuation_status',String,timeout=3)
save('RELOAD_COMPLETED.json',dict(status='two_compute_nodes_reloaded',new=new,preserved=preserved,unit=unit,parameters_unchanged=True,max_observations=1,task_idle=True,actuation_status=act.data,grasp_started=False,timestamp_ns=time.time_ns()))
print(json.dumps(dict(status='compute_reload_complete',new_pids={k:v['pid'] for k,v in new.items()},actuation_status=act.data,output=str(out)),ensure_ascii=False))
