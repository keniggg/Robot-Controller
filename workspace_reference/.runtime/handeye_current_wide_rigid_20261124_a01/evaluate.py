"""Evaluate frozen rigid X; add only fully sealed external return stations. Never fit."""
import os,sys,json,hashlib,importlib.util,argparse
from pathlib import Path
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
import numpy as np
P=Path(__file__).resolve().parent;R=P.parents[1];M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
read=lambda p:json.loads(Path(p).read_text());sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def save(p,d):
 with Path(p).open('x') as f:json.dump(d,f,indent=2,ensure_ascii=False,allow_nan=False)
def offline(event,args):
 if event in ('socket.connect','socket.bind','socket.sendto'):raise RuntimeError('offline only')
sys.addaudithook(offline)
a=argparse.ArgumentParser();a.add_argument('--snapshot',required=True);a=a.parse_args()
c=read(P/'candidate_frozen.json');plan=read(P/'FROZEN_PLAN.json');assert c['plan_sha256']==sha(P/'FROZEN_PLAN.json') and sha(P/'candidate_frozen.json')=='ca7e344c7d68177b4a0fa48425f303af106a30a1b2b5c9175c40882b29475df8'
ep=read(R/'.runtime/handeye_j3_external_evaluation_20261124_a01/FROZEN_PLAN.json');assert sha(ep['evaluator'])==ep['evaluator_sha256']
s=importlib.util.spec_from_file_location('rigid_evaluation',ep['evaluator']);ev=importlib.util.module_from_spec(s);s.loader.exec_module(ev);b,metric,fk,_,anchor,fingerprint=ev.setup()
X0,_=metric.handeye(b.EYE);X=np.array(c['X_tool_camera_link']);variants={'deployed':X0,'new_rigid78':X}
refs={}
for name,x in variants.items():
 tt=np.array([fk(np.array(r['q_rad']))@x@np.array(r['T_camera_board']) for r in plan['training']]);v=np.eye(4);v[:3,3]=tt[:,:3,3].mean(axis=0);v[:3,:3]=metric.matrix(metric.rotation_mean(metric.from_matrix(tt[:,:3,:3])));refs[name]=v
rows=[]
for cohort in ['training','heldout']:
 for r in plan[cohort]:rows.append(dict(r,cohort=cohort))
failed=[];pending=[];cache=P/'external_return';cache.mkdir(exist_ok=True)
for d in sorted(M.glob('handeye_return_repeat_20261124T051516896685Z_s*_j*')):
 if not (d/'terminal.json').exists():pending.append(str(d));continue
 t=read(d/'terminal.json')
 if t['status']!='completed':failed.append({'path':str(d),'terminal_sha256':sha(d/'terminal.json'),'reason':t.get('reason'),'commands_published':t['commands_published']});continue
 f=cache/(d.name+'.json')
 if f.exists():
  r=read(f)
  for p,h in r['sources'].items():assert sha(p)==h,p
 else:
  r=ev.evaluate_station(d,b,metric,fk,ep['references'],anchor,fingerprint);save(f,r)
 r['cohort']='prospective_return';rows.append(r)
scored=[]
for r in rows:
 scores={}
 for name,x in variants.items():
  T=fk(np.array(r['q_rad']))@x@np.array(r['T_camera_board']);ref=refs[name];normal=((T@b.GRID.T-ref@b.GRID.T)[:3].T@ref[:3,2])*1000
  scores[name]=dict(center_mm=float(np.linalg.norm((T@b.CENTER-ref@b.CENTER)[:3])*1000),origin_mm=float(np.linalg.norm(T[:3,3]-ref[:3,3])*1000),rotation_deg=float(np.linalg.norm(metric.from_matrix(ref[:3,:3].T@T[:3,:3]).as_rotvec())*180/np.pi),nine_max_abs_normal_mm=float(np.max(abs(normal))))
 scored.append(dict(station=r['station'],stamp_ns=r['stamp_ns'],cohort=r['cohort'],scores=scores,q_deg=np.degrees(r['q_rad']).tolist()))
def stats(v):return dict(n=len(v),p50=float(np.median(v)),p95=float(np.percentile(v,95)),max=float(max(v)),rms=float(np.sqrt(np.mean(np.square(v)))))
summary={}
for cohort in sorted(set(r['cohort'] for r in scored)):
 rr=[r for r in scored if r['cohort']==cohort];summary[cohort]={name:{k:stats([r['scores'][name][k] for r in rr]) for k in ['center_mm','rotation_deg','nine_max_abs_normal_mm']} for name in variants}
save(P/(a.snapshot+'.json'),dict(candidate_sha256=sha(P/'candidate_frozen.json'),summary=summary,rows=scored,failed=failed,pending=pending,fit_calls=0,physical_commands=0,acceptance_eligible=False,formal_parameters_changed=False))
print(json.dumps(summary),flush=True)
