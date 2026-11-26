"""Registered central differences for differential geometry at the nominal endpoint, zero integration."""
import csv,json,subprocess,os,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from endpoint_native import *
import numpy as np
REG=D/'collision_analysis/endpoint_fd_protocol.json'
def save(p,x):
    with p.open('x') as f:json.dump(x,f,indent=2,ensure_ascii=False,allow_nan=False);f.write('\n')
def run():
    base=rd(D/'candidate_poses/shortlist.json');out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    cfg=rd(REG);table=[];raws={}
    for pose in [base['original_A']]+base['candidates']:
        qs=[np.r_[pose['q_rad'],[-.025,.025]]]
        for i in range(6):
            for h in cfg['h_rad']:
                for sign in (-1,1):
                    v=qs[0].copy();v[i]+=sign*h;qs.append(v)
        rows,header=query(np.asarray(qs),receipt=True);name=pose['name'];raws[name]=dict(header=header,states=rows)
        ks=['world','self','Link8_table','Link8_carton','Link7_table','Link7_carton']
        get=lambda r,k:float(r[k] if k in ('world','self') else r['pairs'][k])
        nom={k:get(rows[0],k) for k in ks};j=1
        for i in range(6):
            for h in cfg['h_rad']:
                m,p=rows[j:j+2];j+=2
                d=dict(candidate=name,joint=i+1,h_rad=h,nominal_world_pair='/'.join([rows[0]['world_a'],rows[0]['world_b']]),minus_world_pair='/'.join([m['world_a'],m['world_b']]),plus_world_pair='/'.join([p['world_a'],p['world_b']]),minus_collision=m['collision']=='true',plus_collision=p['collision']=='true')
                for k in ks:
                    a,b=get(m,k),get(p,k)
                    d.update({k+'_mm_per_rad':1000*(b-a)/(2*h),k+'_left_mm_per_rad':1000*(nom[k]-a)/h,k+'_right_mm_per_rad':1000*(b-nom[k])/h,k+'_minus_m':a,k+'_plus_m':b})
                table.append(d)
    with (out/'six_axis_fd.csv').open('x',newline='') as f:
        w=csv.DictWriter(f,table[0].keys());w.writeheader();w.writerows(table)
    save(out/'raw_fcl_queries.json',raws)
def launch():
    save(REG,dict(h_rad=[1e-4,1e-5,1e-6],primary_rad=1e-5,selection='all six axes separately at all four frozen nominal centers; central and both one-sided derivatives',
        original_scene_and_fingers=True,causal_claim=False))
    work=D/'scripts/path_platform';roster=rd(P/'configs/native_roster_frozen_AB.json')['canonical_source_sha256'].copy()
    roster.update({str(p.resolve()):sha(p) for p in [Path(__file__),D/'scripts/endpoint_native.py',D/'candidate_poses/shortlist.json',EXE,REG]+[p for p in work.rglob('*') if p.is_file()]})
    m=D/'collision_analysis/endpoint_fd_roster.json';save(m,dict(canonical_source_sha256=roster))
    env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1'};env.pop('PYTHONPATH',None)
    cmd=[sys.executable,'-B','-m','simulation_validation.isolation','run','--output',str(D/'collision_analysis/endpoint_fd'),'--source-manifest',str(m),'--storage-backend','ssd','--cpus',str(min(os.sched_getaffinity(0))),'--timeout-sec','120','--',str(Path(__file__).resolve()),'child']
    with (D/'collision_analysis/endpoint_fd_launcher.log').open('xb') as f:subprocess.run(cmd,cwd=work,env=env,check=True,stdout=f,stderr=subprocess.STDOUT)
if __name__=='__main__':
    if sys.argv[1]=='launch':launch()
    else:run()

