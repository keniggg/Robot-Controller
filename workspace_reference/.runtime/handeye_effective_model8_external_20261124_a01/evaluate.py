"""Evaluate one already frozen hypothesis on withheld actual poses. No fitting or devices."""
import os,sys,json,hashlib,importlib.util,ast,time
from pathlib import Path
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
import numpy as np
R=Path('/home/zhuyupei/alicia_wa_full');W=R/'.worktrees/protocol-v3-upgrade'
M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
P=Path(__file__).resolve().parent;F=R/'.runtime/handeye_effective_model8_20261124_a01'
read=lambda p:json.loads(Path(p).read_text())
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def save(p,d):
 with Path(p).open('x') as f:json.dump(d,f,indent=2,ensure_ascii=False,allow_nan=False)
def load(p,n):
 s=importlib.util.spec_from_file_location(n,p);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
def offline(event,args):
 if event in ('socket.connect','socket.bind','socket.sendto'):raise RuntimeError('offline validation only')
sys.addaudithook(offline)
candidate=F/'result/candidate_frozen.json'
assert sha(candidate)=='1af8082209e221409818ba6de9c44176b90a8b94cf26d448dcf54518f59b59af'
c=read(candidate);manifest=read(F/'TRAINING_MANIFEST.json')
assert c['manifest_sha256']==sha(F/'TRAINING_MANIFEST.json')
ep=read(R/'.runtime/handeye_j3_external_evaluation_20261124_a01/FROZEN_PLAN.json')
assert sha(ep['evaluator'])==ep['evaluator_sha256']
ev=load(ep['evaluator'],'frozen_canonical_ev');b,metric,fk,_,anchor,fingerprint=ev.setup()
def no_child(event,args):
 if event in ('subprocess.Popen','os.system'):raise RuntimeError('offline evaluation prohibits child execution after dependency initialization')
sys.addaudithook(no_child)
X0,_=metric.handeye(b.EYE);Xp=np.array(read(manifest['initial_X'])['X_tool_camera_link']);Xe=np.array(c['X_tool_camera_link'])
off=np.radians(c['effective_offsets_deg']);assert off.shape==(6,) and off[0]==off[3]==off[5]==0
variants={'deployed':(X0,np.zeros(6)),'PARK':(Xp,np.zeros(6)),'effective8':(Xe,off)}
train=manifest['records'];assert len(train)==58
refs={}
for name,(X,o) in variants.items():
 T=np.array([fk(np.array(r['q_rad'])+o)@X@np.array(r['T_camera_board']) for r in train]);ref=np.eye(4)
 ref[:3,3]=T[:,:3,3].mean(axis=0);ref[:3,:3]=metric.matrix(metric.rotation_mean(metric.from_matrix(T[:,:3,:3])))
 refs[name]=ref
dirs=[];excluded=[]
for d in sorted(M.glob('handeye_j3_adaptive_20261124T044740604678Z_s*_j*')):
 t=read(d/'terminal.json')
 if t['status']!='completed':excluded.append({'path':str(d),'status':t['status'],'reason':t.get('reason'),'commands':t['commands_published']});continue
 g=read(next(d.glob('*post_hold_geometry.json')))
 assert np.degrees(g['accepted_positions_rad'][2])>=25
 dirs.append(d)
assert len(dirs)==20
for d in sorted(M.glob('handeye_wide_second_axis_reorder_20261124T035841461154Z_s*_j*')):
 if read(d/'terminal.json')['status']=='completed':dirs.append(d)
bindings={str(candidate):sha(candidate),str(F/'TRAINING_MANIFEST.json'):sha(F/'TRAINING_MANIFEST.json'),str(__file__):sha(__file__)}
for d in dirs:
 for p in [d/'terminal.json',d/'events.jsonl',next(d.glob('*post_hold_geometry.json'))]:bindings[str(p)]=sha(p)
save(P/'FROZEN_PLAN.json',{'scope':'All 20 complete J3>=25 stations, two withheld reorder stations and seven original heldout stations. Same58 training references for all variants. No fit or deployment.','bindings':bindings,'exclude_failed':excluded,'stations':[str(d) for d in dirs],'candidate_offsets_deg':c['effective_offsets_deg'],'physical_commands':0})
rows=[]
for r in manifest['heldout']:
 rows.append(dict(station=r['station'],cohort='original_heldout',q_rad=r['q_rad'],T_camera_board=r['T_camera_board'],stamp_ns=r['stamp_ns'],sources=r['source_bindings']))
for i,d in enumerate(dirs):
 try:r=ev.evaluate_station(d,b,metric,fk,ep['references'],anchor,fingerprint)
 except Exception as exc:
  save(P/('FAILED_'+d.name+'.json'),{'error_type':type(exc).__name__,'error':str(exc),'station':str(d)});raise
 save(P/(d.name+'.json'),r);r['cohort']='high_J3_withheld' if 'j3_adaptive' in d.name else 'reorder_withheld';rows.append(r)
 print('CANONICAL',i+1,d.name,round(r['q_deg'][2],3),flush=True)
def stats(v):return dict(n=len(v),p50=float(np.median(v)),p95=float(np.percentile(v,95)),max=float(max(v)),rms=float(np.sqrt(np.mean(np.square(v)))))
scored=[]
for r in rows:
 scores={}
 for name,(X,o) in variants.items():
  T=fk(np.array(r['q_rad'])+o)@X@np.array(r['T_camera_board']);ref=refs[name]
  normal=((T@b.GRID.T-ref@b.GRID.T)[:3].T@ref[:3,2])*1000
  scores[name]=dict(center_mm=float(np.linalg.norm((T@b.CENTER-ref@b.CENTER)[:3])*1000),origin_mm=float(np.linalg.norm(T[:3,3]-ref[:3,3])*1000),rotation_deg=float(np.linalg.norm(metric.from_matrix(ref[:3,:3].T@T[:3,:3]).as_rotvec())*180/np.pi),nine_max_abs_normal_mm=float(np.max(abs(normal))))
 scored.append(dict(station=r['station'],cohort=r['cohort'],stamp_ns=r['stamp_ns'],q_deg=np.degrees(r['q_rad']).tolist(),scores=scores))
summary={}
for cohort in sorted(set(r['cohort'] for r in scored)):
 group=[r for r in scored if r['cohort']==cohort]
 summary[cohort]={name:{key:stats([r['scores'][name][key] for r in group]) for key in ('center_mm','origin_mm','rotation_deg','nine_max_abs_normal_mm')} for name in variants}
save(P/'RESULTS.json',{'summary':summary,'rows':scored,'training_references':{n:T.tolist() for n,T in refs.items()},'fit_calls':0,'physical_commands':0,'candidate_deployed':False,'acceptance_eligible':False,'failure_records':excluded})
print('SUMMARY',json.dumps(summary))
