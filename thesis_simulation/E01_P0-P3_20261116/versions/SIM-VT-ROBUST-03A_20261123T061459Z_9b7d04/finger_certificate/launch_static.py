"""Register paired sample coordinates, then run the original diagnostic-only native FCL adapter."""
import hashlib,json,os,shutil,subprocess,sys
from pathlib import Path
import numpy as np
here=Path(__file__).resolve().parent
v=here.parent.parent
r3=v/'SIM-VT-ROBUST-03_20261123T054621Z_30d457'
r2=v/'SIM-VT-ROBUST-02_20261123T031125Z_069836'
r1=v/'SIM-VT-ROBUST-01_20261122T120214Z_b6197c'
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def read(p):return json.loads(p.read_text())
def put(p,x):
    with p.open('x',encoding='utf-8') as f:json.dump(x,f,ensure_ascii=False,indent=1);f.write('\n')
def had(base,name):
    p=base/name
    manifest={i.split('  ',1)[1].lstrip('./'):i[:64] for i in (base/'SHA256SUMS').read_text().splitlines()}
    assert manifest[name]==sha(p)
    return p
items=read(had(r3,'finger_audit/input_hashes.json'))
frozen={val['path']:val['sha256'] for val in items.values()}
for p,h in frozen.items():assert sha(Path(p))==h
p=had(r2,'candidate_paths/B/trajectory.npz'); e=had(r2,'error_sets/sets.npz'); b=had(r2,'continuous_certificates/final_path_binding.json')
roster_old=read(had(r2,'configs/frozen_sources_baseline.json'))['items']
for path,rec in roster_old.items():
    if '/models/frozen_scene/assets/' in path:
        assert sha(Path(path))==rec['sha256']
        frozen[path]=rec['sha256']
tf=np.load(p,allow_pickle=False)['ref'];corners=np.load(e,allow_pickle=False)['corners']
legs=read(b)['methods']['B'];assert legs['trajectory']['sha256']==sha(p) and tf.shape==(37617,8) and corners.shape==(64,6)
source=Path(items['input_128']['path']);measured=read(source)['qpos'][6:8]
queries=[]
for leg in legs['leg_bounds']:
    start,end=leg['begin_index'],leg['end_index_inclusive']
    for k in (1,2,3):
        idx=start+(end-start)*k//4
        assert start<idx<end
        for name,err in [('nominal',np.zeros(6))]+[('corner_'+str(j),x) for j,x in enumerate(corners)]:
            q6=(tf[idx,:6]+err).tolist()
            for code,qf in [('reference',tf[idx,6:].tolist()),('source_offset',measured)]:
                queries.append(dict(station=idx,error=name,finger_state=code,q8=q6+qf))
plan=here/'sample_plan.json'
put(plan,dict(purpose='Counterfactual constant source-offset check; no endpoint admission. No physics, control, or new pose search.',
    selection='Per leg, floor(k*n_intervals/4), k=1,2,3. At each station use nominal and all 64 archived box corners. Compare reference/observed fingers at identical q6.',
    adapter_directory=str(r1/'scripts'),path_sha256=sha(p),source_sha256=sha(source),errors_sha256=sha(e),queries=queries))
platform=here/'native_platform'; (platform).mkdir()
template=r2/'source_snapshot/cert_platform'
for old in sorted(template.rglob('*')):
    if not old.is_file() or '__pycache__' in old.parts:continue
    had(r2,old.relative_to(r2).as_posix())
    target=platform/old.relative_to(template);target.parent.mkdir(parents=True,exist_ok=True)
    if old.name=='experiment_storage.json':
        config=read(old)
        for k in ('experiment_root','archive_root','ros_log_root','maintenance_root'):config['backends']['ssd'][k]=str(here.parent if k=='experiment_root' else here)
        put(target,config)
    else:shutil.copyfile(old,target)
for new in [p,e,b,plan,here/'native_sample.py',Path(__file__),*(x for x in platform.rglob('*') if x.is_file())]:frozen[str(new)]=sha(new)
roster=here/'native_roster.json';put(roster,dict(canonical_source_sha256=frozen))
env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1');env.pop('PYTHONPATH',None)
cmd=[sys.executable,'-B','-m','simulation_validation.isolation','run','--output',str(here/'native_static_run'),'--source-manifest',str(roster),'--storage-backend','ssd','--cpus',str(max(os.sched_getaffinity(0))),'--timeout-sec','120','--',str(here/'native_sample.py')]
with (here/'native_launch.log').open('xb') as f:
    subprocess.run(cmd,cwd=platform,env=env,stdout=f,stderr=subprocess.STDOUT,timeout=155,check=True)
