"""One bounded fixed-board return experiment. Original live diagnostic checks each command."""
import sys,os,json,hashlib,subprocess,time
from pathlib import Path
from datetime import datetime,timezone
W=Path.cwd();R=W.parents[1];P=Path(__file__).resolve().parent;C=R/'.runtime/handeye_sampling3_candidate_20261124_a01'
M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
read=lambda p:json.loads(Path(p).read_text());sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
plan=read(P/'FROZEN_PLAN.json');assert W==R/'.worktrees/protocol-v3-upgrade'
assert sha(C/'wider_board_step.py')=='cf9049eff9fd6dca2068fc572a98f990a37c1dc49c38ebe9ed82d3ab9ae0c7af'
assert subprocess.check_output(['findmnt','-n','-T',str(M),'-o','UUID,FSTYPE'],text=True).split()==['32eb02e3-31f1-42c4-9b1a-6af81f5751e3','ext4']
assert not (P/'EXECUTION_CONSUMED.json').exists(),'single run already used'
for p,h in plan['sources'].items():assert sha(p)==h,p
tag='handeye_return_repeat_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ');out=M/tag;out.mkdir()
def save(p,d):
 with Path(p).open('x') as f:json.dump(d,f,indent=2,ensure_ascii=False,allow_nan=False)
sources={str(p):sha(p) for p in [*C.glob('*.py'),P/'rank.py',P/'run.py',P/'FROZEN_PLAN.json']}
save(P/'EXECUTION_CONSUMED.json',dict(output=str(out),sources=sources));save(out/'FROZEN_PLAN.json',dict(plan=plan,sources=sources,user_scope='Current fixed-board automatic calibration; exact return repeat with original live protection; no deployment/enable/grasp.'))
print('OUTPUT',out,flush=True);previous=None;started=time.monotonic()
cmd=[str(W/'tools/with_local_realsense_sdk.sh'),sys.executable,'-B']
for n in range(1,plan['max_steps']+2):
 if (out/'STOP_AFTER_STEP').exists():raise SystemExit('external stop requested')
 if time.monotonic()-started>1200:raise SystemExit('finite experiment budget reached')
 for p,h in sources.items():assert sha(p)==h,p
 f=out/('rank_%02d.json'%n)
 subprocess.run([*cmd,str(P/'rank.py'),str(previous) if previous else 'NONE',str(f)],check=True,stdout=subprocess.DEVNULL)
 r=read(f)
 if r['target_reached'] or not r['chosen']:
  save(out/'END.json',dict(target_reached=r['target_reached'],previous=str(previous),completed_steps=n-1,remaining_steps=r['remaining_steps'],choices=r['choices']));print('END_ROUTE',r['target_reached'],previous,flush=True);break
 if n>plan['max_steps']:raise SystemExit('maximum step count reached')
 c=r['chosen'];station=M/(tag+'_s%02d_j%d'%(n,c['joint']));args=[*cmd,str(C/'wider_board_step.py'),'--out',str(station),'--joint',str(c['joint']),'--words',str(c['words']),'--execute']
 if previous:args+=['--previous',str(previous)]
 print('START',n,'remaining',r['remaining_steps'],c,flush=True)
 with (out/('step_%02d.log'%n)).open('xb') as log:ret=subprocess.run(args,stdout=log,stderr=subprocess.STDOUT)
 t=read(station/'terminal.json');print('END',n,ret.returncode,t['status'],t['commands_published'],t.get('reason'),flush=True)
 if ret.returncode or t['status']!='completed' or t['commands_published']!=1 or not t['archive_writer']['archive_complete']:
  save(out/'END.json',dict(failed_step=str(station),original_exit_code=ret.returncode,reason=t.get('reason'),completed_steps=n-1));raise SystemExit(ret.returncode or 1)
 previous=station
