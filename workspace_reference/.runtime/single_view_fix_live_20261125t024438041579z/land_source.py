import ast,hashlib,json,os,stat,subprocess,sys,time,xmlrpc.client
from pathlib import Path
import rospy,rosgraph
from std_msgs.msg import Bool,String
from alicia_flexible_grasp_supervisor.msg import GraspState
s=Path(__file__).resolve().parent;p=json.loads((s/'plan.json').read_text());w=Path(p['worktree']);manifest_path=Path(p['manifest']);m=json.loads(manifest_path.read_text());sys.path.insert(0,str(w/'tools'));from experiment_storage import select
storage=select('ssd',config_path=w/'.runtime/experiment_storage.json');out=storage.maintenance_root/p['run_id'];identity=storage.validate(out);out.mkdir(exist_ok=False);(s/'output.json').write_text(json.dumps(dict(output=str(out)))+'\n')
def save(name,data):
 with (out/name).open('x') as f:json.dump(data,f,ensure_ascii=False,indent=2);f.write('\n')
def sha(f):return hashlib.sha256(Path(f).read_bytes()).hexdigest()
def git(*args):return subprocess.check_output(['git',*args],cwd=w)
rospy.init_node('approved_single_view_source_landing',anonymous=True,disable_rosout=True)
manual=rospy.wait_for_message('/gui/joint_direct_mode',Bool,timeout=3);task=rospy.wait_for_message('/grasp/state',GraspState,timeout=3)
assert manual.data and manual._connection_header.get('callerid')=='/alicia_supervisor_gui' and rospy.get_param('/gui/joint_direct_mode') is True
assert not task.active and task._connection_header.get('callerid')=='/grasp_task_node'
assert rospy.get_param('/grasp/unknown_observe_return_max_observations')==1
assert git('branch','--show-current').decode().strip()==m['formal_branch'] and git('rev-parse','HEAD').decode().strip()==m['formal_head']
assert sha(m['patch_path'])==m['patch_sha256']
rels=[row['relative_path'] for row in m['files']]
exclude=['.',*[':(exclude)'+r for r in rels]];outside=git('diff','--binary','--',*exclude);index=git('diff','--cached','--binary');status=git('status','--porcelain=v1','-z')
(out/'existing_unstaged.patch').write_bytes(git('diff','--binary'));(out/'existing_index.patch').write_bytes(index);(out/'existing_status.z').write_bytes(status)
records=[]
for row in m['files']:
 src=Path(row['source']);dst=w/row['relative_path'];assert not src.is_symlink() and src.is_file();assert sha(src)==row['candidate_sha256'];ast.parse(src.read_text())
 if row['operation']=='replace':assert dst.is_file() and not dst.is_symlink() and sha(dst)==row['formal_before_sha256']
 else:assert not dst.exists() and not dst.is_symlink()
 records.append(dict(row,target=str(dst),before_mode=stat.S_IMODE(dst.stat().st_mode) if dst.exists() else None))
save('authorization_and_baseline.json',dict(user_instruction=p['user_instruction'],authorized_scope='five sealed source files + idle compute reload + one new aligned grasp; no extra observation count',manifest_path=str(manifest_path),manifest_sha256=sha(manifest_path),storage=identity,branch=m['formal_branch'],head=m['formal_head'],files=records))
for row in records:
 if row['operation']=='replace':
  dst=Path(row['target']);backup=out/'originals'/row['relative_path'];backup.parent.mkdir(parents=True,exist_ok=True)
  with backup.open('xb') as f:f.write(dst.read_bytes())
  os.chmod(backup,0o600);assert sha(backup)==row['formal_before_sha256'];row['backup']=str(backup)
save('backups_verified.json',dict(files=records))
applied=[]
try:
 for row in records:
  dst=Path(row['target']);src=Path(row['source'])
  if row['operation']=='replace':assert sha(dst)==row['formal_before_sha256']
  else:assert not dst.exists()
  temp=dst.with_name('.'+dst.name+'.'+p['run_id']+'.pending');fd=os.open(temp,os.O_WRONLY|os.O_CREAT|os.O_EXCL,row['before_mode'] or 0o664)
  with os.fdopen(fd,'wb') as f:f.write(src.read_bytes());f.flush();os.fsync(f.fileno())
  os.chmod(temp,row['before_mode'] or 0o664);assert sha(temp)==row['candidate_sha256'];os.replace(temp,dst);applied.append(str(dst));assert sha(dst)==row['candidate_sha256']
 assert git('diff','--binary','--',*exclude)==outside,'unrelated tracked diff changed'
 assert git('diff','--cached','--binary')==index,'index changed'
 newstatus=git('status','--porcelain=v1','-z');before_rows=set(status.split(b'\0'));after_rows=set(newstatus.split(b'\0'));expected_new={b'?? '+row['relative_path'].encode() for row in records if row['operation']=='add'}
 assert after_rows-before_rows==expected_new and not before_rows-after_rows,'unexpected status changes'
 (out/'actual_fix.patch').write_bytes(Path(m['patch_path']).read_bytes())
 save('SOURCE_LANDED.json',dict(status='five_approved_files_installed_not_yet_reloaded',applied=applied,files=records,unrelated_diff_unchanged=True,index_unchanged=True,only_expected_untracked_additions=True,max_observations=1,timestamp_ns=time.time_ns()))
 print(json.dumps(dict(output=str(out),applied=applied,index_unchanged=True),ensure_ascii=False))
except BaseException as exc:
 save('SOURCE_LANDING_FAILED.json',dict(error=repr(exc),applied=applied));raise
