"""Prepare all valid primary source perturbations; skip already queried anchors."""
import os,subprocess,sys
from pathlib import Path
import numpy as np
from native_readback import P,D,T,G,SEG,read,checked,save,sha

def primary():
    data=np.load(checked(G,'tracking/joint_feedback.npz'));f=data['local_step']>0
    e=data['q_native'][f]-data['ctrl'][f];src=data['local_step'][f]
    path=np.load(checked(T,'candidate_paths/B/trajectory.npz'))['ref']
    anchors=np.load(P/'native_registered/actual_fcl.npz');already=set(zip(anchors['stage'],anchors['variant'],anchors['old_formal_local_step']))
    parts=[];keys=[];ref=[];steps=[];arms=[]
    for name,(i,j) in SEG.items():
        ix=src[src<=j-i]; row=i+ix
        for kind in ('arm_only','arm_and_fingers'):
            keep=np.array([(name,kind,int(k)) not in already for k in ix])
            es=e[ix[keep]-1].copy()
            if kind=='arm_only':es[:,6:]=0.
            parts.append(path[row[keep]]+es);steps.extend(ix[keep]);ref.extend(row[keep]);arms.extend([kind]*keep.sum());keys.extend([name]*keep.sum())
    np.savez_compressed(P/'static_primary_inputs.npz',q8=np.vstack(parts),stage=np.array(keys),variant=np.array(arms),
                          row=np.array(ref),old_formal_local_step=np.array(steps))

def launch(name):
    if name=='primary':primary()
    dep=P/('static_'+name+'_inputs.npz');pf=P/'static_platform'
    roster=read(P/'static_registered_roster.json')['canonical_source_sha256']
    for src,h in roster.items():assert sha(src)==h
    for src in (Path(__file__),dep):roster[str(src)]=sha(src)
    m=P/('static_'+name+'_roster.json');save(m,{'canonical_source_sha256':roster})
    env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1',PYTHONDONTWRITEBYTECODE='1');env.pop('PYTHONPATH',None)
    cpus=sorted(os.sched_getaffinity(0))[-3:]
    cmd=[sys.executable,'-B','-m','simulation_validation.isolation','run','--output',str(P/('native_'+name)),'--source-manifest',str(m),'--storage-backend','ssd','--cpus',','.join(map(str,cpus)),'--timeout-sec','650','--',str(P/'native_readback.py'),'child',str(dep)]
    with (P/('static_'+name+'_launch.log')).open('xb') as f:subprocess.run(cmd,cwd=pf,stdout=f,stderr=subprocess.STDOUT,env=env,check=True,timeout=700)
if __name__=='__main__':launch(sys.argv[1])

