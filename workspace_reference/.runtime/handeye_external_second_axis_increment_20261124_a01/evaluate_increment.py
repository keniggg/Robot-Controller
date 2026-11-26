"""Five new externally held-out stations; frozen evaluator/candidate, no fit."""
from pathlib import Path
import hashlib,importlib.util,json,sys
ROOT=Path('/home/zhuyupei/alicia_wa_full');P=Path(__file__).resolve().parent
source=ROOT/'.runtime/handeye_external_second_axis_20261124_a01/evaluate.py'
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def save(p,d):
 with Path(p).open('x') as f:json.dump(d,f,ensure_ascii=False,indent=2,allow_nan=False);f.write('\n')
plan=json.loads((P/'FROZEN_PLAN.json').read_text());assert sha(source)==plan['evaluator_sha256']
spec=importlib.util.spec_from_file_location('bound_external_evaluator',source);e=importlib.util.module_from_spec(spec);spec.loader.exec_module(e)
b,metric,fk,refs,anchor,fingerprint=e.setup()
for i,item in enumerate(plan['stations'],1):
 d=Path(item['path']);assert sha(d/'terminal.json')==item['terminal_sha256']
 try:r=e.evaluate_station(d,b,metric,fk,refs,anchor,fingerprint)
 except Exception as exc:
  save(P/('station_%02d_FAILED.json'%i),{'path':str(d),'error':repr(exc),'fit_calls':0});raise
 save(P/('station_%02d.json'%i),r);print('EVALUATED',i,r['station'],r['corners'],r['rms_px'],flush=True)
print('COMPLETE',len(plan['stations']),'fit_calls=0',flush=True)
