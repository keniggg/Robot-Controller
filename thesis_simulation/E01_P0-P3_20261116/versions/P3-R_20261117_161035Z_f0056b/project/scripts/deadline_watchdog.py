from pathlib import Path
import datetime,json,time,os,signal,sys
r=Path(sys.argv[1]);policy=json.loads((r/'deadline_policy.json').read_text());deadline=policy['deadline_epoch']
def save(p,x):p.write_text(json.dumps(x,ensure_ascii=False,indent=2)+'\n')
while time.time()<deadline:
 done=r/'reports/completion_state.json'
 if done.exists() and json.loads(done.read_text()).get('status')=='FINISHED_BEFORE_DEADLINE':
  save(r/'logs/deadline_guard_result.json',{'status':'cancelled_current_task_finished','fixed_deadline_utc':policy['deadline_utc']});sys.exit(0)
 time.sleep(min(10,max(.1,deadline-time.time())))
state={'status':'PAUSED_AT_USER_DEADLINE','at_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'deadline_utc':policy['deadline_utc'],'next_step_requires_user_instruction':True}
save(r/'pause_latch.json',state);save(r/'logs/USER_PAUSE_REQUESTED.json',state)
checkpoint=r/'checkpoints/user_deadline';checkpoint.mkdir(parents=True,exist_ok=True)
metadata=[]
for base in ['reports','results','logs']:
 for p in (r/base).rglob('*.json'):
  if p.is_file():metadata.append({'path':str(p.relative_to(r)),'bytes':p.stat().st_size})
save(checkpoint/'progress_index.json',{'state':state,'available_metadata':metadata,'raw_data_kept_in_place':True})
# Cooperative handlers get first chance. Only registered task-owned processes
# with matching creation identity can receive a signal. Never touches ROS/devices.
try:
 import psutil
 for p in (r/'logs/process_registry').glob('*.json'):
  reg=json.loads(p.read_text())
  if reg.get('finished'):continue
  try:
   proc=psutil.Process(reg['pid'])
   if abs(proc.create_time()-reg['create_time'])<.01:proc.send_signal(signal.SIGINT)
  except (psutil.NoSuchProcess,psutil.AccessDenied):pass
except ImportError:pass
save(r/'reports/session_state.json',state)
save(r/'logs/deadline_guard_result.json',{'status':'pause_latched','checkpoint':str(checkpoint),'policy':policy})
print('USER DEADLINE PAUSE LATCHED',flush=True)
