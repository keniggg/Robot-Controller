"""Single-node, manual-mode reload of the two approved Python sources."""
from collections import Counter, defaultdict
import difflib
import hashlib
import json
import os
from pathlib import Path
import shutil
import stat
import subprocess
import sys
import tempfile
import threading
import time
import xmlrpc.client

import rosgraph
import rospy
from actionlib_msgs.msg import GoalStatusArray
from alicia_flexible_grasp_supervisor.msg import GraspState
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Header

work = Path.cwd().resolve()
candidate = Path(__file__).resolve().parent
ssd = Path('/home/zhuyupei/ssd_data')
session = ssd / '实验记录/Robot-Controller/ros_log/gen36_direct_sdk_commit_20261122_a01'
out = session / 'aperture_task_reload_a01'
old_pid = 438701
node = '/grasp_task_node'
core = 'alicia-gen36-direct-sdk-commit-a01.service'
unit = 'alicia-gen36-aperture-task-a01.service'
wrapper = str(work / 'devel/lib/alicia_grasp_modes/mode_aware_grasp_task.py')
source = work / 'src/alicia_flexible_grasp_supervisor'
base = json.loads((candidate / 'boundary_original.json').read_bytes())['raw_hashes']
fixed = json.loads((candidate / 'boundary_candidate.json').read_bytes())['raw_hashes']
targets = [source/'scripts/grasp_task_node.py', source/'src/alicia_flexible_grasp/vision/regular_box_inference.py']
mount = subprocess.check_output(['findmnt','-n','-o','TARGET,FSTYPE,UUID','-T',str(session)],text=True).split()
assert mount == [str(ssd),'ext4','32eb02e3-31f1-42c4-9b1a-6af81f5751e3'], mount
out.mkdir()
summary = dict(written=[], old_stopped=False, new_started=False, unit=unit, mount=mount, files=[])
def save(name, value):
    (out/name).write_text(json.dumps(value, indent=2, ensure_ascii=False) + '\n')
def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
def service_main(n):
    return int(subprocess.check_output(['systemctl','--user','show',n,'-p','MainPID','--value'],text=True))
def wait(test, seconds):
    until = time.monotonic() + seconds
    while time.monotonic() < until:
        if test(): return
        time.sleep(.1)
    raise RuntimeError('timeout: '+test.__name__)
def main():
    assert service_main(core) == 438600
    assert subprocess.run(['systemctl','--user','show',unit,'-p','LoadState','--value'],capture_output=True,text=True).stdout.strip()=='not-found'
    backup=out/'backup'; backup.mkdir()
    evidence=out/'offline'; evidence.mkdir()
    for name in ('boundary_original.json','boundary_candidate.json','isolated_pytest.log','junit.xml',
                 'replay_aperture_boundary.py','test_scoped_box.py','launch_verified_task.py'):
        shutil.copy2(candidate/name,evidence/name)
    for p in targets:
        assert p.resolve()==p and digest(p)==base[str(p)] and digest(candidate/p.name)==fixed[str(p)], p
        shutil.copy2(p,backup/p.name)
        assert digest(backup/p.name)==base[str(p)]
        shutil.copy2(candidate/p.name,evidence/p.name)
        text=''.join(difflib.unified_diff(p.read_text().splitlines(True),(candidate/p.name).read_text().splitlines(True),str(p),str(candidate/p.name)))
        (evidence/(p.name+'.patch')).write_text(text)
        summary['files'].append(dict(path=str(p),before=base[str(p)],after=fixed[str(p)],backup=str(backup/p.name)))
    save('source_binding.json',dict(files=summary['files'],wrapper=wrapper,approval='批准加载修复，保持手动和静止'))
    rospy.init_node('gen36_task_reload_witness',anonymous=True,disable_rosout=True)
    master=rosgraph.Master(rospy.get_name())
    def identity(n):
        uri=master.lookupNode(n)
        code,_,pid=xmlrpc.client.ServerProxy(uri).getPid(rospy.get_name())
        assert code==1
        return pid,uri
    original=json.loads((session/'postrestart.json').read_bytes())['nodes']
    old_ids={n:identity(n) for n in original}
    assert all(old_ids[n][0]==original[n]['pid'] for n in original)
    assert old_ids[node][0]==old_pid
    proc=Path('/proc')/str(old_pid)
    argv=[v.decode() for v in (proc/'cmdline').read_bytes().split(b'\0') if v]
    assert argv[1:4] == [wrapper,'/grasp/start:=/grasp/internal_start','__name:=grasp_task_node'] and len(argv)==5 and argv[-1].startswith('__log:=')
    cwd=str((proc/'cwd').resolve())
    env={k.decode():v.decode() for entry in (proc/'environ').read_bytes().split(b'\0') if entry for k,v in [entry.split(b'=',1)]}
    assert env['ALICIA_STORAGE_BACKEND']=='ssd'
    summary['old_pids']={n:i[0] for n,i in old_ids.items()}
    lock=threading.Lock()
    samples=[]; states={}; changes=defaultdict(list); events=Counter()
    topics={'joint':('/alicia_d/accepted_joint_states',JointState),'manual':('/gui/joint_direct_mode',Bool),
            'task':('/grasp/state',GraspState),'epoch':('/alicia_d/control_reference_epoch',Header),
            'arm_status':('/alicia_controller/follow_joint_trajectory/status',GoalStatusArray),
            'hand_status':('/hand_controller/follow_joint_trajectory/status',GoalStatusArray),
            'joint_command':('/joint_commands',rospy.AnyMsg),'torque_request':('/demonstration',rospy.AnyMsg),
            'arm_goal':('/alicia_controller/follow_joint_trajectory/goal',rospy.AnyMsg),
            'hand_goal':('/hand_controller/follow_joint_trajectory/goal',rospy.AnyMsg)}
    def receive(msg,k):
        now=time.monotonic()
        with lock:
            if k=='joint':
                if msg.header.frame_id=='sdk_measured' and msg._connection_header.get('callerid')=='/alicia_d_driver_node':
                    samples.append((now,msg.header.stamp.to_nsec(),tuple(msg.position)))
                return
            if k in ('joint_command','torque_request','arm_goal','hand_goal'):
                events[k]+=1
                return
            if k=='manual':
                if msg._connection_header.get('callerid')!='/alicia_supervisor_gui':return
                v=msg.data
            elif k=='task':v=[msg.active,msg.state,msg.message]
            elif k=='epoch':v=msg.stamp.to_nsec()
            else:v=[s.status for s in msg.status_list if s.status in (0,1,6,7)]
            if states.get(k)!=v:changes[k].append([time.time_ns(),v])
            states[k]=v
    subs=[rospy.Subscriber(t,ty,receive,callback_args=k,queue_size=50) for k,(t,ty) in topics.items()]
    def before_ready():
        with lock:
            return (states.get('manual') is True and states.get('task',[True])[0] is False
                    and states.get('arm_status')==[] and states.get('hand_status')==[]
                    and states.get('epoch',0)>0 and len(samples)>=12)
    wait(before_ready,8)
    def ensure_manual_stationary():
        assert rospy.get_param('/gui/joint_direct_mode') is True
        with lock:
            recent=samples[-12:]
            assert before_idle() and len(recent)==12 and time.monotonic()-recent[-1][0]<.3
            assert recent[-1][1]>recent[0][1] and len({q for _,_,q in recent})==1, 'stationary SDK feedback not established'
    def before_idle():
        return states['manual'] is True and states['task'][0] is False and states['arm_status']==[] and states['hand_status']==[]
    ensure_manual_stationary()
    with lock:
        summary['before_state']=dict(states)
        first=len(samples)-1
        counts_before=events.copy()
    for p in targets:
        assert digest(p)==base[str(p)]
        with tempfile.NamedTemporaryFile(dir=p.parent,delete=False,prefix='.'+p.name+'.') as tmp:
            tmp.write((candidate/p.name).read_bytes())
            os.fchmod(tmp.fileno(),stat.S_IMODE(p.stat().st_mode));tmp.flush();os.fsync(tmp.fileno())
        staged=Path(tmp.name)
        assert digest(staged)==fixed[str(p)] and digest(p)==base[str(p)]
        os.replace(staged,p);summary['written'].append(str(p));assert digest(p)==fixed[str(p)]
    ensure_manual_stationary()
    assert identity(node)==old_ids[node]
    response=xmlrpc.client.ServerProxy(old_ids[node][1]).shutdown(rospy.get_name(),'approved idle grasp task Python update')
    assert response[0]==1,response
    wait(lambda:not proc.exists(),12)
    summary['old_stopped']=True
    env['ROS_LOG_FILENAME']=str(out/'grasp_task_node.log')
    allowed=[k for k in env if k in ('PATH','LANG','LD_LIBRARY_PATH','CMAKE_PREFIX_PATH','OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','GRASP6D_URL','GRASP_RECORD_ROOT') or k.startswith(('ROS','PYTHON','ALICIA_'))]
    names=['systemd-run','--user','--unit='+unit,'--property=Restart=no','--property=BindsTo='+core,
           '--property=After='+core,'--property=StandardOutput=append:'+str(out/'task_console.log'),
           '--property=StandardError=append:'+str(out/'task_console.log'),'--working-directory='+cwd]
    names+=['--setenv='+k+'='+env[k] for k in sorted(allowed)]
    names+=[argv[0],'-B',str(evidence/'launch_verified_task.py'),str(out/'source_binding.json')]+argv[2:4]+['__log:='+env['ROS_LOG_FILENAME']]
    rc = subprocess.run(names).returncode
    if rc:
        raise RuntimeError('single-node systemd-run exited '+str(rc))
    summary['new_started']=True
    def started():
        try:
            p,uri=identity(node);services=dict(master.getSystemState()[2])
            return (p!=old_pid and p==service_main(unit) and services.get('/grasp/internal_start')==[node]
                    and services.get('/grasp_mode/reset_task')==[node] and states.get('task',[])[:2]==[False,'IDLE'])
        except Exception:return False
    wait(started,20)
    time.sleep(1.5)
    ensure_manual_stationary()
    fresh={n:identity(n)[0] for n in old_ids}
    assert all(fresh[n]==old_ids[n][0] for n in fresh if n!=node)
    modules=[json.loads(line) for line in (out/'actual_modules.jsonl').read_text().splitlines()]
    assert {r['path']:r['sha256'] for r in modules}==fixed and all(r['pid']==fresh[node] for r in modules)
    with lock:
        selected=samples[first:]
        summary.update(new_pids=fresh,after_state=dict(states),changes=dict(changes),sample_count=len(selected),
                       measured_span=[max(col)-min(col) for col in zip(*(q for _,_,q in selected))],
                       source_stamp_range=[selected[0][1],selected[-1][1]],
                       command_counts={k:events[k]-counts_before[k] for k in ('joint_command','torque_request','arm_goal','hand_goal')})
    assert summary['before_state']['epoch']==summary['after_state']['epoch']
    assert not any(summary['command_counts'].values()) and max(summary['measured_span'])==0
    summary['verified']=True
    for sub in subs:sub.unregister()
try:
    main()
except Exception as exc:
    summary['failure']=repr(exc)
    raise
finally:
    save('reload_result.json',summary)
