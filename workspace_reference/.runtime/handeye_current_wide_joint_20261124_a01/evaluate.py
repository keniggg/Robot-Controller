"""Same current-assembly cohort and prospective return for frozen paired and rigid candidates."""
import os,sys,json,hashlib,importlib.util,argparse
from pathlib import Path
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
import numpy as np
P=Path(__file__).resolve().parent;R=P.parents[1];M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance');Q=R/'.runtime/handeye_current_wide_rigid_20261124_a01'
read=lambda p:json.loads(Path(p).read_text());sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def save(p,d):
 with Path(p).open('x') as f:json.dump(d,f,indent=2,ensure_ascii=False,allow_nan=False)
def offline(event,args):
 if event in ('socket.connect','socket.bind','socket.sendto'):raise RuntimeError('offline only')
sys.addaudithook(offline)
a=argparse.ArgumentParser();a.add_argument('--snapshot',required=True);a=a.parse_args()
c=read(P/'candidate_frozen.json');fp=read(P/'FROZEN_PLAN.json');assert sha(P/'candidate_frozen.json')=='70a195ab40b40386d463bd5ffa094988cd467dc8483384e432f7e366e5c6cbe7' and sha(P/'FROZEN_PLAN.json')==c['plan_sha256'];assert sha(fp['input_plan'])==fp['input_plan_sha256'];plan=read(fp['input_plan'])
ep=read(R/'.runtime/handeye_j3_external_evaluation_20261124_a01/FROZEN_PLAN.json');assert sha(ep['evaluator'])==ep['evaluator_sha256'];s=importlib.util.spec_from_file_location('current_pair_ev',ep['evaluator']);ev=importlib.util.module_from_spec(s);s.loader.exec_module(ev);b,metric,fk,_,anchor,fingerprint=ev.setup()
X0,_=metric.handeye(b.EYE);variants={'deployed':(X0,np.zeros(6)),'new_rigid78':(np.array(read(Q/'candidate_frozen.json')['X_tool_camera_link']),np.zeros(6)),'paired_effective78':(np.array(c['X_tool_camera_link']),np.radians(c['effective_offsets_deg']))}
refs={}
for n,(X,o) in variants.items():
 tt=np.array([fk(np.array(r['q_rad'])+o)@X@np.array(r['T_camera_board']) for r in plan['training']]);v=np.eye(4);v[:3,3]=tt[:,:3,3].mean(axis=0);v[:3,:3]=metric.matrix(metric.rotation_mean(metric.from_matrix(tt[:,:3,:3])));refs[n]=v
rows=[dict(r,cohort=role) for role in ['training','heldout'] for r in plan[role]];cache=P/'external_return';cache.mkdir(exist_ok=True);failures=[];pending=[]
for d in sorted(M.glob('handeye_return_repeat_20261124T051516896685Z_s*_j*')):
 if not (d/'terminal.json').exists():pending.append(str(d));continue
 t=read(d/'terminal.json')
 if t['status']!='completed':failures.append({'path':str(d),'reason':t.get('reason'),'commands_published':t['commands_published'],'terminal_sha256':sha(d/'terminal.json')});continue
 dest=cache/(d.name+'.json');prior=Q/'external_return'/dest.name
 if dest.exists() or prior.exists():
  r=read(dest if dest.exists() else prior)
  for p,h in r['sources'].items():assert sha(p)==h,p
 else:r=ev.evaluate_station(d,b,metric,fk,ep['references'],anchor,fingerprint)
 if not dest.exists():save(dest,r)
 rows.append(dict(r,cohort='prospective_return'))
scores=[];transforms={n:[] for n in variants}
for r in rows:
 dd={}
 for n,(X,o) in variants.items():
  T=fk(np.array(r['q_rad'])+o)@X@np.array(r['T_camera_board']);ref=refs[n];normal=((T@b.GRID.T-ref@b.GRID.T)[:3].T@ref[:3,2])*1000;transforms[n].append(T)
  dd[n]=dict(center_mm=float(np.linalg.norm((T@b.CENTER-ref@b.CENTER)[:3])*1000),rotation_deg=float(np.linalg.norm(metric.from_matrix(ref[:3,:3].T@T[:3,:3]).as_rotvec())*180/np.pi),nine_max_abs_normal_mm=float(np.max(abs(normal))))
 scores.append(dict(station=r['station'],stamp_ns=r['stamp_ns'],cohort=r['cohort'],q_deg=np.degrees(r['q_rad']).tolist(),scores=dd))
def stats(v):return dict(n=len(v),p50=float(np.median(v)),p95=float(np.percentile(v,95)),max=float(max(v)),rms=float(np.sqrt(np.mean(np.square(v)))))
summary={}
for cohort in sorted(set(r['cohort'] for r in scores)):
 rr=[r for r in scores if r['cohort']==cohort];summary[cohort]={n:{k:stats([r['scores'][n][k] for r in rr]) for k in ['center_mm','rotation_deg','nine_max_abs_normal_mm']} for n in variants}
pairwise={}
for n,tt in transforms.items():
 pairwise[n]=dict(max_center_distance_mm=max(float(np.linalg.norm((a@b.CENTER-bb@b.CENTER)[:3])*1000) for i,a in enumerate(tt) for bb in tt[:i]),max_nine_signed_plane_displacement_mm=max(float(np.max(abs(((a@b.GRID.T-bb@b.GRID.T)[:3].T@bb[:3,2])))*1000) for i,a in enumerate(tt) for bb in tt[:i]))
save(P/(a.snapshot+'.json'),dict(candidate_sha256=sha(P/'candidate_frozen.json'),summary=summary,pairwise_current_board=pairwise,rows=scores,failed=failures,pending=pending,fit_calls=0,physical_commands=0,acceptance_eligible=False,formal_parameters_changed=False))
print(json.dumps({'summary':summary,'pairwise':pairwise}),flush=True)
