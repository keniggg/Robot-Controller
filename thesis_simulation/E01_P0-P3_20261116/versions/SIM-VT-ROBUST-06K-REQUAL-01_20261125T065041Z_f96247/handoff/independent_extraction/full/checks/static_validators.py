"""Run the four frozen PREBUILD numerical readers on actual MJB-derived raw evidence only."""
import argparse,csv,hashlib,json,subprocess,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
STAGES=('model_structure','state_108','geometry_136','fcl_85')
def sha(p):
 h=hashlib.sha256()
 with p.open('rb') as f:
  for data in iter(lambda:f.read(1<<20),b''):h.update(data)
 return h.hexdigest()
def get(p):return json.loads(p.read_bytes())
def save(p,x):
 p.write_text(json.dumps(x,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
def verify(prime,receipt_dir):
 receipt_dir.mkdir(parents=True,exist_ok=False);model=ROOT/'model/new_stop_bench.mjb'; identity=sha(model); freeze=get(ROOT/'sources/IDENTITY.json')
 src={'model_blob':model, 'native_capture_library':ROOT/'validators/static_probe'}
 for k in ('structure','equilibrium','state_native','fcl'):src[k]=prime/(k+'.json')
 for k,n in [('state_before','state_before.bin'),('state_after','state_after.bin'),('mesh_arrays','mesh_arrays.npz')]:src[k]=prime/n
 for row in csv.DictReader((ROOT/'checks/base/basis/meshes.csv').open(encoding='utf-8-sig')):
  mesh=ROOT/'sources/bench/assets'/row['file']
  if sha(mesh)!=row['sha256']:raise ValueError(str(mesh))
  src['stl_'+row['mesh']]=mesh
 state=get(src['state_native']);fcl=get(src['fcl'])
 for k in ('state_before_sha256','state_after_sha256','process_instance','model_object','data_object'):
  if fcl[k]!=state[k]:raise ValueError('cross process or state: '+k)
 if sha(src['native_capture_library'])!=fcl['mapped_library_sha256']:raise ValueError('query executable does not match live capture')
 # Stage keys required by PREBUILD are added to copies, never to native receipts.
 enriched=receipt_dir/'binding';enriched.mkdir()
 build=freeze['case_id']; shared=dict(build_id=build,model_sha256=identity)
 for k in ('structure','equilibrium','state_native','fcl'):
  observed=get(src[k])
  if 'model_sha256' in observed and observed['model_sha256']!=identity:raise ValueError('model byte digest mismatch '+k)
  path=enriched/(k+'.json');save(path,dict(observed,**shared));src[k]=path
 source_pin=receipt_dir/'source_records.json'
 save(source_pin,{k:{'file':p.relative_to(ROOT).as_posix(),'sha256':sha(p)} for k,p in src.items()})
 origin=enriched/'origin.json'
 save(origin,dict(shared,scope='independently_reviewed_new_build',source_recipe_sha256=freeze['source_recipe'],xml_sha256=freeze['frozen_xml'],derivation='local read-only independent consumer; current user research scope; no external release approval'))
 src['origin']=origin
 for s in STAGES:
  raw=enriched/('raw_'+s+'.json');save(raw,dict(shared,stage=s,mode='new_model',producer_instance=state['process_instance'],postbuild_step_calls=0,raw_capture_manifest_sha256=sha(source_pin)))
  src['raw_'+s]=raw
 manifest=ROOT/('MODEL_EVIDENCE_'+receipt_dir.name+'.json')
 save(manifest,dict(shared,schema='06K-PREBUILD/post-build/v1',mode='new_model',mujoco_version='3.2.3',xml_sha256=freeze['frozen_xml'],source_recipe_sha256=freeze['source_recipe'],files={k:dict(path=p.relative_to(ROOT).as_posix(),sha256=sha(p))for k,p in src.items()}))
 results={}
 for s in STAGES:
  command=[sys.executable,'-B',str(ROOT/'checks/base'/(s+'_check.py')),'--manifest',str(manifest),'--manifest-sha256',sha(manifest),'--ledger',str(receipt_dir/'ledger')]
  t=time.monotonic()
  proc=subprocess.run(command,capture_output=True,text=True)
  (receipt_dir/(s+'.log')).write_text(proc.stdout+proc.stderr)
  rr=get(receipt_dir/'ledger'/s/sha(manifest)/'result.json')
  results[s]=dict(status=rr['status'],reason=rr.get('reason'),values=rr.get('values'),returncode=proc.returncode,elapsed_s=time.monotonic()-t)
 save(receipt_dir/'results.json',results)
 return results
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('capture',type=Path);p.add_argument('out',type=Path)
 a=p.parse_args();r=verify(a.capture.resolve(),a.out.resolve());print(json.dumps({k:(v['status'],v['reason']) for k,v in r.items()}));sys.exit(any(v['returncode'] for v in r.values()))
