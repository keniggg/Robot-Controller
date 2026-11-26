"""Only cached canonical matrices. No detector, solver, bag or device access."""
import ast,csv,hashlib,json,math,os,sys,xml.etree.ElementTree as ET
from pathlib import Path
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
def guard(event,args):
 if event in ('socket.connect','socket.bind','socket.sendto','subprocess.Popen','os.system'):raise RuntimeError('OFFLINE_FORBIDDEN:'+event)
 if event=='open' and isinstance(args[0],str) and (args[0].endswith('.bag') or args[0].startswith('/dev/tty')):raise RuntimeError('RAW_OR_DEVICE_OPEN_FORBIDDEN')
sys.addaudithook(guard)
import numpy as np
from scipy.spatial.transform import Rotation
import yaml
P=Path(__file__).resolve().parent
sha=lambda f:hashlib.sha256(Path(f).read_bytes()).hexdigest()
read=lambda f:json.loads(Path(f).read_text())
def save(f,d):
 with Path(f).open('x') as h:json.dump(d,h,ensure_ascii=False,indent=2,allow_nan=False);h.write('\n')
frozen=read(P/'FROZEN_INPUTS.json')
for f,h in dict(frozen['bindings'],**frozen['raw_source_bindings']).items():assert sha(f)==h,f
src=Path(frozen['metric_source']);names=['matrix','from_matrix','rotation_mean','rotation','MetricFk','handeye'];nodes=[n for n in ast.parse(src.read_text()).body if isinstance(n,(ast.FunctionDef,ast.ClassDef)) and n.name in names];assert len(nodes)==len(names)
e={'np':np,'Rotation':Rotation,'math':math,'ET':ET,'hashlib':hashlib,'yaml':yaml};exec(compile(ast.Module(body=nodes,type_ignores=[]),str(src),'exec'),e)
fk=e['MetricFk'](Path(frozen['urdf']).read_text());matrix=e['matrix'];rot=e['from_matrix'];rotmean=e['rotation_mean'];X0,_=e['handeye'](Path(frozen['eye']))
park=read(frozen['park_candidate']);assert park['input_manifest_sha256']==sha(frozen['solver_inputs'])
Xs={'deployed':X0,'e690':np.asarray(read(frozen['e690_candidate'])['X_tool_camera_link']),'PARK':np.asarray(park['X_tool_camera_link'])}
for name,X in Xs.items():assert X.shape==(4,4) and np.max(abs(X[:3,:3].T@X[:3,:3]-np.eye(3)))<1e-7 and abs(np.linalg.det(X[:3,:3])-1)<1e-7,name
manifest=read(frozen['solver_inputs']);unavailable=[r for r in manifest['records'] if r['status']!='available'];rows=[r.copy() for r in manifest['records'] if r['status']=='available']
for f in frozen['extra_entire_external']:
 r=read(f);r.update(group='board_20261124',original_role=r['role'],role='external_reorder_whole_station',source_bindings={f:sha(f)});rows.append(r)
assert len({r['station'] for r in rows})==len(rows)==50
byid={r['station']:r for r in rows}
# Confirm all solver observations retain the original canonical q/C/stamp, not edited scores.
for r in rows:
 candidates=[]
 for f in r['source_bindings']:
  if Path(f).name=='canonical_observations.json':candidates.extend(x for x in read(f) if x['station']==r['station'])
  elif Path(f).name.startswith('station_') and Path(f).suffix=='.json':
   d=read(f)
   if isinstance(d,dict) and d.get('station')==r['station']:candidates.append(d)
 assert candidates,r['station']
 for old in candidates:
  assert old['stamp_ns']==r['stamp_ns'] and np.array_equal(old['q_rad'],r['q_rad']) and np.array_equal(old['T_camera_board'],r['T_camera_board']),r['station']
CENTER=np.array([.09,.0675,0,1]);GRID=np.array([[x,y,0,1] for y in [0,.0675,.135] for x in [0,.09,.18]])
refs={}
for group,ids in frozen['reference_stations'].items():
 assert all(byid[s]['group']==group for s in ids)
 refs[group]={}
 for name,X in Xs.items():
  ts=[fk(np.asarray(byid[s]['q_rad']))@X@np.asarray(byid[s]['T_camera_board']) for s in ids];Y=np.eye(4);Y[:3,3]=np.mean([t[:3,3] for t in ts],axis=0);Y[:3,:3]=matrix(rotmean(rot(np.array([t[:3,:3] for t in ts]))));refs[group][name]=Y
out=[]
for r in rows:
 scores={};A=fk(np.asarray(r['q_rad']));C=np.asarray(r['T_camera_board'])
 for name,X in Xs.items():
  T=A@X@C;Y=refs[r['group']][name];normal=((T@GRID.T-Y@GRID.T)[:3].T@Y[:3,2])*1000
  scores[name]=dict(origin_mm=float(np.linalg.norm(T[:3,3]-Y[:3,3])*1000),center_mm=float(np.linalg.norm((T@CENTER-Y@CENTER)[:3])*1000),nine_signed_normal_mm=normal.tolist(),nine_max_abs_normal_mm=float(np.max(abs(normal))),rotation_deg=float(np.degrees(np.linalg.norm(rot(Y[:3,:3].T@T[:3,:3]).as_rotvec()))),T_base_board=T.tolist())
 out.append(dict(station=r['station'],stamp_ns=r['stamp_ns'],group=r['group'],park_role=r['role'],previous_role=r.get('original_role'),scores=scores))
cohorts={'current_PARK_training30':[r for r in out if r['group']=='board_20261124' and r['park_role']=='training'],'current_frozen_heldout7':[r for r in out if r['group']=='board_20261124' and r['park_role'].startswith('heldout')],'current_reorder_external2':[r for r in out if r['park_role']=='external_reorder_whole_station'],'old_reference5_not_PARK_training':[r for r in out if r['group']=='board_20261123' and r['park_role']=='training'],'old_heldout5':[r for r in out if r['group']=='board_20261123' and r['park_role'].startswith('heldout')],'old_excluded_duplicate1':[r for r in out if r['park_role']=='excluded_near_duplicate']}
cohorts['current_all_untrained9']=cohorts['current_frozen_heldout7']+cohorts['current_reorder_external2']
assert [len(cohorts[k]) for k in list(cohorts)[:6]]==[30,7,2,5,5,1]
def stats(v):return dict(n=len(v),rms=float(np.sqrt(np.mean(np.square(v)))),p50=float(np.median(v)),p95=float(np.percentile(v,95)),max=float(max(v)))
summaries={g:{x:{k:stats([r['scores'][x][k] for r in rr]) for k in ['origin_mm','center_mm','nine_max_abs_normal_mm','rotation_deg']} for x in Xs} for g,rr in cohorts.items()}
result={'frozen_inputs_sha256':sha(P/'FROZEN_INPUTS.json'),'script_sha256':sha(__file__),'fit_calls':0,'pnp_calls':0,'bag_reads':0,'source_binding_count':len(frozen['raw_source_bindings']),'rows':out,'summary':summaries,'cohort_stations':{g:[r['station'] for r in rr] for g,rr in cohorts.items()},'reference_transforms':{g:{n:t.tolist() for n,t in rr.items()} for g,rr in refs.items()},'unavailable_preserved':[{'station':r['station'],'role':r['role'],'status':r['status']} for r in unavailable],'acceptance_eligible':False,'interpretation':'Common reference cohorts for all three X comparisons: current PARK30, old original5; no cross-board shared Y. These reference-conditioned residuals differ from earlier e690 original13-reference reports. Training goodness is not holdout validation. Old reference5 establish only old Y and did not train PARK X.'}
save(P/'RESULTS.json',result)
with (P/'per_station.csv').open('x',newline='') as f:
 w=csv.writer(f);w.writerow(['station','group','park_role','stamp_ns','calibration','origin_mm','center_mm','normal_max_mm','rotation_deg'])
 for r in out:
  for n,s in r['scores'].items():w.writerow([r['station'],r['group'],r['park_role'],r['stamp_ns'],n,s['origin_mm'],s['center_mm'],s['nine_max_abs_normal_mm'],s['rotation_deg']])
print(json.dumps(summaries,ensure_ascii=False));print('FIT_CALLS=0 PNP_CALLS=0 BAG_READS=0')
