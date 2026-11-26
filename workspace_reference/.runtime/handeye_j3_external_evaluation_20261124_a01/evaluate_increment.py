"""Completed stations only; cached prior results untouched, frozen three X."""
import argparse,hashlib,importlib.util,json,os
from pathlib import Path
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
P=Path(__file__).resolve().parent
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
read=lambda p:json.loads(Path(p).read_text())
def save(p,d):
 with Path(p).open('x') as f:json.dump(d,f,ensure_ascii=False,indent=2,allow_nan=False);f.write('\n')
a=argparse.ArgumentParser();a.add_argument('--snapshot',required=True);a=a.parse_args();plan=read(P/'FROZEN_PLAN.json')
assert sha(plan['evaluator'])==plan['evaluator_sha256'] and sha(plan['reference_source'])==plan['reference_source_sha256']
for p,h in plan['bindings'].items():assert sha(p)==h,p
spec=importlib.util.spec_from_file_location('cached_evaluator',plan['evaluator']);ev=importlib.util.module_from_spec(spec);spec.loader.exec_module(ev)
b,metric,fk,_,anchor,fingerprint=ev.setup();refs=plan['references'];np=b.np
inventory=[];failures=[];pending=[]
for pre in plan['prefixes']:
 for d in sorted(ev.M.glob(pre+'_s*_j*')):
  if not (d/'terminal.json').exists():pending.append(str(d));continue
  t=read(d/'terminal.json')
  if t['status']!='completed':failures.append({'station':str(d),'terminal_sha256':sha(d/'terminal.json'),'terminal':t});continue
  assert t['archive_writer']['archive_complete'];inventory.append({'station':str(d),'terminal_sha256':sha(d/'terminal.json')})
save(P/(a.snapshot+'_inventory.json'),{'completed':inventory,'failures':failures,'pending':pending,'script_sha256':sha(__file__),'frozen_plan_sha256':sha(P/'FROZEN_PLAN.json')})
rows=[];new=0
for item in inventory:
 d=Path(item['station']);out=P/(d.name+'.json');failure=P/(d.name+'_FAILED.json');assert not failure.exists(),'previous mismatch retained'
 if out.exists():
  row=read(out)
  for p,h in row['sources'].items():assert sha(p)==h,p
 else:
  try:row=ev.evaluate_station(d,b,metric,fk,refs,anchor,fingerprint)
  except Exception as exc:save(failure,{'station':str(d),'error':repr(exc)});raise
  row['reference_note']='PARK30 current training reference for each X, from frozen cached evaluation; not original e69013.'
  save(out,row);new+=1
 rows.append(row);print('STATION',d.name,'J2/J3',row['q_deg'][1:3],{n:s['center_mm'] for n,s in row['scores'].items()},flush=True)
def stats(v):return dict(n=len(v),rms=float(np.sqrt(np.mean(np.square(v)))),p50=float(np.median(v)),p95=float(np.percentile(v,95)),max=float(max(v)))
summary={n:{k:stats([r['scores'][n][k] for r in rows]) for k in ['origin_mm','center_mm','nine_max_abs_normal_mm','rotation_deg']} for n in refs}
save(P/(a.snapshot+'.json'),{'completed_count':len(rows),'new_canonical_count':new,'summary_vs_PARK30_reference':summary,'station_files':[str(P/(r['station']+'.json')) for r in rows],'failed_count':len(failures),'pending_count':len(pending),'fit_calls':0,'acceptance_eligible':False,'batch_final':False})
print('SUMMARY',json.dumps(summary),flush=True)
