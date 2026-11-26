"""Register and run a finite original native planning-only stage in the original sandbox."""
import argparse
import json
import os
import subprocess
import sys
from pathlib import Path
from native_prepare import BASE, BUILD, CHECKPOINT, CONF, MODEL, ROOT, WORK, read, save, sha


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('label',choices=['A_f1391','AB'])
    ap.add_argument('--candidate-file',type=Path)
    args=ap.parse_args()
    if args.candidate_file:
        data=read(args.candidate_file)
        poses=data['ordered_pose_vectors']
        explicit_source=[args.candidate_file]
    else:
        import numpy as np
        cap=BASE/'raw/contact_attempt_001/vision/capture_states/001391.npy'
        state=np.load(cap,allow_pickle=False,mmap_mode='r')
        poses=[dict(id='A_f1391',q=state[1:7].tolist(),source=str(cap),sha256=sha(cap),scope='six named arm joints from historical f1391 solely as geometric design reference')]
        explicit_source=[cap]
    qual=ROOT/'plans'/('native_'+args.label)
    config=ROOT/'configs'/('native_query_'+args.label+'.json')
    manifest=ROOT/'configs'/('native_roster_'+args.label+'.json')
    child=ROOT/'source_snapshot/native_check.py'
    nominal=read(CHECKPOINT)
    save(config,dict(id=args.label,ordered_pose_vectors=poses,start_q=nominal['qpos'][:6],
        native_config=str(CONF),source_kind=nominal['kind'],physics_steps=0,formal=False,
        limits={'RRTConnect_budget_s':5.,'velocity_scaling':.15,'acceleration_scaling':.2,
                'longest_valid_segment_fraction':.005,'dense_joint_increment_rad':.005},objective='prospective native geometry check only'))
    sources=[*explicit_source,child,Path(__file__), ROOT/'source_snapshot/native_prepare.py',CHECKPOINT,
        BUILD/'native_static', BUILD/'native_static.cpp',CONF,MODEL,config, BASE/'source_snapshot/native/pilot01_readonly.py',
        BASE/'models/research/observed_state_measured_camera_collision.urdf', BASE/'models/research/alicia_original.srdf']
    sources.extend(p for p in WORK.rglob('*') if p.is_file())
    sources.extend(p for p in (MODEL.parent/'assets').iterdir() if p.is_file())
    save(manifest,dict(canonical_source_sha256={str(p.resolve()):sha(p) for p in sources}))
    env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1'}
    env.pop('PYTHONPATH',None)
    prog=[sys.executable,'-B','-m','simulation_validation.isolation']
    argv=['--output',str(qual),'--source-manifest',str(manifest),'--storage-backend','ssd',
        '--cpus',str(min(os.sched_getaffinity(0))),'--timeout-sec','90','--',str(child),str(config)]
    for op in ('plan','run'):
        cmd=prog+[op]+argv
        with (ROOT/'plans'/('native_'+args.label+'_'+op+'.json')).open('xb') as stream:
            code=subprocess.run(cmd,cwd=WORK,env=env,stdout=stream,stderr=subprocess.STDOUT,timeout=115).returncode
        if code:
            raise RuntimeError('Original native isolation / child returned '+str(code))


if __name__=='__main__':
    main()

