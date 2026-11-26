"""One native KDL attempt per distinct recorded target FK, seeded from the actual independently surveyed start."""
import argparse
import json
import math
import os
import subprocess
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from native_pair_routes import ROOT, CONF, SOURCE, WORK, EXE, URDF, SRDF, MODEL, read, ref, sha, save

HERE=Path(__file__).resolve()


def main(mode,config):
    if mode=='prepare':
        cfg=read(ROOT/'configs/native_candidate_ledger.json')
        frames={}
        for label in ['main_A_pairs','B_branches','aux_pairs']+['batch%02d'%n for n in range(5)]:
            stage=ROOT/'plans'/('fcl_'+label)
            assert read(stage/'isolation_result.json')['passed']
            for entry in stage.glob('endpoint_*_result.json'):
                name=entry.name[len('endpoint_'):-len('_result.json')]
                j=read(entry)
                if name in frames:
                    continue
                frames[name]=dict(endpoint=ref(entry),valid=j['endpoint_valid'],transform=list(map(float,j['tool0_endpoint'])))
        key=read(ROOT/'geometry/finalists.json')['A_id']
        frames[key]=frames.pop('A')
        frames.pop('start')
        # Equal arm solutions share exact FK and a single native call; name aliases remain in the receipt.
        by_tf={}
        for name,pose in frames.items():
            k=tuple(pose['transform'])
            if k not in by_tf:by_tf[k]=dict(source_pose=pose,aliases=[])
            by_tf[k]['aliases'].append(name)
        original_limit=read(CONF)['ik_timeout_sec']
        save(config,dict(cases=list(by_tf.values()),ik_timeout_s=original_limit,start_snapshot=ref(SOURCE),
            source_seed='original measured six-axis joint state; native KDL initializes each query from that seed',
            distinct_A_B_role_count=len(frames),other_source_endpoint_labels=cfg['total_rows']))
        files=[HERE,Path(__file__).parent/'native_pair_routes.py',config,SOURCE,CONF,EXE,URDF,SRDF,MODEL]
        files.extend(Path(v['source_pose']['endpoint']['path']) for v in by_tf.values())
        files.extend(p for p in (MODEL.parent/'assets').iterdir() if p.is_file())
        files.extend(p for p in WORK.rglob('*') if p.is_file())
        manifest=ROOT/'configs/ik_roster.json'
        save(manifest,dict(canonical_source_sha256={str(p.resolve()):sha(p) for p in files}))
        out=ROOT/'plans/native_kdl'
        cmd=[sys.executable,'-B','-m','simulation_validation.isolation','run','--output',str(out),'--source-manifest',str(manifest),
            '--storage-backend','ssd','--cpus',str(min(os.sched_getaffinity(0))),'--timeout-sec','120','--',str(HERE),'child']
        env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1'};env.pop('PYTHONPATH',None)
        with (ROOT/'plans/kdl_launcher.json').open('xb') as f:
            subprocess.run(cmd,cwd=WORK,env=env,stdout=f,stderr=subprocess.STDOUT,check=True,timeout=135)
        return
    assert os.environ['INTEGRATED_SANDBOX']=='1'
    data=read(config);cases=data['cases']
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    queries=[dict(operation='ik',source_sha256=sha(SOURCE),target=z['source_pose']['transform'],timeout_sec=data['ik_timeout_s']) for z in cases]
    save(out/'requests.json',queries)
    res=subprocess.run([str(EXE),str(URDF),str(SRDF),str(CONF),str(MODEL.parent/'assets'),str(SOURCE)],
        input=''.join(json.dumps(q)+'\n' for q in queries),capture_output=True,text=True,timeout=105,check=True)
    (out/'native.stdout').write_text(res.stdout);(out/'native.stderr').write_text(res.stderr)
    results=[json.loads(l[11:]) for l in res.stdout.splitlines() if l.startswith('SIM_RESULT ')]
    assert len(results)==len(queries)
    rows=[]
    for case,answer,req in zip(cases,results,queries):
        solved=answer.get('solved')=='true'
        row=dict(aliases=case['aliases'],solved=solved,collision_free_solution=answer.get('valid')=='true',
            stop=answer.get('error') if 'error' in answer else 'SOLVED' if solved else 'NATIVE_KDL_NO_SOLUTION_WITHIN_ORIGINAL_SINGLE_REQUEST',
            timeout_sec=req['timeout_sec'],target_source=case['source_pose']['endpoint'],wall_s=answer.get('wall_sec'))
        if solved:
            R=list(map(float,answer['solution_tool0_transform']));T=req['target']
            row['translation_error_m']=math.sqrt(sum((R[i]-T[i])**2 for i in (3,7,11)))
            trace=sum(R[i]*T[i] for i in (0,1,2,4,5,6,8,9,10))
            row['rotation_error_deg']=math.degrees(math.acos(max(-1.,min(1.,(trace-1)/2))))
            row['native_q_rad']=list(map(float,answer['solution']))
        rows.append(row)
    save(out/'readback.json',dict(rows=rows,queries=len(queries),solved=sum(x['solved'] for x in rows),
        physical_motion=False,scope='unseeded-by-candidate KDL from same measured starting state. An IK failure with finite timeout is recorded separately from a known joint-space planning witness.'))


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('mode',choices=['prepare','child'])
    main(ap.parse_args().mode,ROOT/'configs/native_ik_targets.json')

