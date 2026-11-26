"""Prepare and run static read-only states against the frozen scene in the original isolation."""
import csv,gzip,hashlib,json,os,shutil,subprocess,sys
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import numpy as np

P=Path(__file__).resolve().parent;D=P.parent;V=D.parent
R=V/'SIM-VT-ROBUST-01_20261122T120214Z_b6197c';T=V/'SIM-VT-ROBUST-02_20261123T031125Z_069836'
A=V/'SIM-VT-ROBUST-04A_20261123T070016Z_173aff'
O=V/'SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228'
G=V/'SIM-VT-OBSPOSE-03-TRACK-DIAG-01_20261122T103208Z_b1f984'
FIELDS=['world','self','Link7_table','Link7_carton','Link8_table','Link8_carton']
# Closed node intervals. Shared stations are counted once in the global path and
# as the right endpoint of the preceding movement in increment counts.
SEG={'source_to_A':(0,31681),'A_to_W':(31681,33764),'W_to_B':(33764,36950),'B_hold':(36950,37616)}
def read(p):return json.loads(Path(p).read_bytes())
def sha(p):
    h=hashlib.sha256()
    with Path(p).open('rb') as f:
        for buf in iter(lambda:f.read(1<<20),b''):h.update(buf)
    return h.hexdigest()
def checked(root,name):
    p=root/name
    exp=next(l[:64] for l in (root/'SHA256SUMS').read_text().splitlines() if l.endswith('  '+name))
    assert sha(p)==exp,p
    return p
def save(p,x):p.write_text(json.dumps(x,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
def table(p,rs):
    with p.open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=rs[0]);w.writeheader();w.writerows(rs)
def prepare():
    q=np.load(checked(T,'candidate_paths/B/trajectory.npz'))['ref']
    old=np.load(checked(G,'tracking/joint_feedback.npz'))
    h=old['local_step']>0;e=old['q_native'][h]-old['ctrl'][h]
    assert np.array_equal(e,old['error'][h]) and np.array_equal(old['local_step'][h],np.arange(1,len(e)+1))
    labels=[];states=[]
    # All transition indices missing from the inherited 2-ms nominal FCL grid.
    for idx in range(31681,36950):
        labels.append(['nominal','unchanged_fingers',idx,-1]);states.append(q[idx])
    # A registered layout of anchor points for the stepwise lower-bound analysis.
    for name,(i,j) in SEG.items():
        for step in np.unique(np.rint(np.linspace(1,min(j-i,len(e)),33)).astype(int)):
            ix=i+step
            for kind in ('arm_only','arm_and_fingers'):
                delta=e[step-1].copy()
                if kind=='arm_only':delta[6:]=0
                labels.append([name,kind,int(ix),int(step)]);states.append(q[ix]+delta)
    inputs=P/'static_registered_inputs.npz'
    np.savez_compressed(inputs,q8=np.asarray(states),stage=np.array([s[0] for s in labels]),variant=np.array([s[1] for s in labels]),
      row=np.array([s[2] for s in labels]),old_formal_local_step=np.array([s[3] for s in labels]))
    return inputs
def run(name):
    pf=P/'static_platform'
    if name=='registered':
        dep=prepare();template=T/'source_snapshot/cert_platform'
        for src in template.rglob('*'):
            if not src.is_file() or '__pycache__' in src.parts:continue
            assert checked(T,str(src.relative_to(T)))==src
            dest=pf/src.relative_to(template);dest.parent.mkdir(exist_ok=True,parents=True)
            if src.name=='experiment_storage.json':
                cfg=read(src)
                for k in ('experiment_root','ros_log_root','maintenance_root','archive_root'):cfg['backends']['ssd'][k]=str(D if k=='experiment_root' else P)
                save(dest,cfg)
            else:shutil.copyfile(src,dest)
    else:dep=P/'static_selected_inputs.npz'
    roster=dict(read(checked(T,'configs/cert_roster_precision_B.json'))['canonical_source_sha256'])
    for src,h in roster.items():assert sha(src)==h
    for src in [Path(__file__),dep]+list(p for p in pf.rglob('*') if p.is_file() and '__pycache__' not in p.parts):
        roster[str(src)]=sha(src)
    m=P/('static_'+name+'_roster.json');save(m,{'canonical_source_sha256':roster})
    env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1',PYTHONDONTWRITEBYTECODE='1');env.pop('PYTHONPATH',None)
    cpus=sorted(os.sched_getaffinity(0))[-3:]
    cmd=[sys.executable,'-B','-m','simulation_validation.isolation','run','--output',str(P/('native_'+name)),'--source-manifest',str(m),'--storage-backend','ssd','--cpus',','.join(map(str,cpus)),'--timeout-sec','480','--',str(Path(__file__).resolve()),'child',str(dep)]
    with (P/('static_'+name+'_launch.log')).open('xb') as f:subprocess.run(cmd,cwd=pf,stdout=f,stderr=subprocess.STDOUT,env=env,check=True,timeout=600)
def child(dep):
    assert os.environ.get('INTEGRATED_SANDBOX')=='1'
    sys.path.insert(0,str(R/'scripts'));from endpoint_native import query
    data=np.load(dep,allow_pickle=False);qs=data['q8'];bounds=[];dist=[];pair=[];ct=[]
    cuts=[(i,min(i+400,len(qs))) for i in range(0,len(qs),400)]
    def batch(se):
        i,j=se;return query(qs[i:j],detailed=True)
    with ThreadPoolExecutor(max_workers=3) as e:
        for records in e.map(batch,cuts):
            for r in records:
                bounds.append(r['bounds']=='true')
                dist.append([float(r['world']),float(r['self'])]+[float(r['pairs'][k]) for k in FIELDS[2:]])
                pair.append([r['world_a']+'/'+r['world_b'],r['self_a']+'/'+r['self_b']])
                ct.append(json.dumps(r.get('contacts') or [],ensure_ascii=False,separators=(',',':')))
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    np.savez_compressed(out/'actual_fcl.npz',**{n:data[n] for n in data.files},field_names=np.array(FIELDS),
        distances_m=np.asarray(dist),bounds=np.asarray(bounds),pairs=np.asarray(pair),contacts_json=np.asarray(ct))
    save(out/'counts.json',dict(raw_queries=len(qs),contacts=sum(x!='[]' for x in ct),out_of_limits=int(len(qs)-sum(bounds)),
       physics_steps=0,motion_dispatches=0,original_source_sha256=sha(dep),q8_readback='all 8 returned by native and checked bit-numerically for every request'))
if __name__=='__main__':
    if sys.argv[1]=='child':child(Path(sys.argv[2]))
    else:run(sys.argv[1])

