"""Evaluate registered endpoint sets / directed branches on one independently measured world.
All operations are static original MoveIt/FCL queries. No wire command or controller.
"""
import argparse
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]
PARENT=ROOT.parent/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
OLD=ROOT.parent/'SIM-VT-OBSPOSE-01_20261122T082246Z_bcd240'
MODEL=PARENT/'models/frozen_scene/model.xml'
CONF=ROOT.parent/'SIM-VT-FIXTURE-02_20261119T095348Z_f41a80/plans/native_stationary/native/native_configuration.json'
URDF=PARENT/'models/research/observed_state_measured_camera_collision.urdf'
SRDF=PARENT/'models/research/alicia_original.srdf'
MOD=PARENT/'source_snapshot/native/pilot01_readonly.py'
RADIUS=OLD/'source_snapshot/native_continuous.py'
EXE=ROOT/'source_snapshot/native_pair_build/native_measured'
SOURCE=ROOT/'audit/init/independent_camera_settled/observed_start.json'
WORK=ROOT/'source_snapshot/native_platform'
HERE=Path(__file__).resolve()


def read(p):
    return json.loads(p.read_bytes())


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def ref(p):
    return dict(path=str(p),sha256=sha(p))


def save(p,obj):
    with p.open('x') as f:
        json.dump(obj,f,ensure_ascii=False,indent=2,allow_nan=False)
        f.write('\n')


def loadmod(name,path):
    spec=importlib.util.spec_from_file_location(name,str(path))
    mod=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def launch(label):
    config=ROOT/'configs'/('native_routes_'+label+'.json')
    specs=read(config)
    assert specs['measured_source']==ref(SOURCE)
    assert read(ROOT/'raw/independent_settled/isolation_result.json')['passed']
    paths=[config,SOURCE,MOD,RADIUS,HERE,EXE,MODEL,URDF,SRDF,CONF, ROOT/'source_snapshot/native_pair_build/native_measured.cpp']
    paths += [Path(file['path']) for file in specs['geometric_sources']]
    for r in specs['geometric_sources']:
        assert ref(Path(r['path']))==r
    paths+=[p for p in WORK.rglob('*') if p.is_file()]
    paths+=[p for p in (MODEL.parent/'assets').iterdir() if p.is_file()]
    out=ROOT/'plans'/('fcl_'+label)
    roster=ROOT/'configs'/('native_roster_'+label+'.json')
    save(roster,dict(canonical_source_sha256={str(p.resolve()):sha(p) for p in paths}))
    args=[sys.executable,'-B','-m','simulation_validation.isolation','run','--output',str(out),'--source-manifest',str(roster),
        '--storage-backend','ssd','--cpus',str(min(os.sched_getaffinity(0))),'--timeout-sec','480',
        '--',str(HERE),'child',label]
    env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1'};env.pop('PYTHONPATH',None)
    with (ROOT/'plans'/('launch_'+label+'.json')).open('xb') as log:
        subprocess.run(args,cwd=WORK,env=env,stdout=log,stderr=subprocess.STDOUT,timeout=500,check=True)


def path_bound(api,native,out,label,i,a,b,radii):
    # Arc displacement is bounded by sum_i r_i |delta q_i| even for simultaneous joint rotations.
    delta=[y-x for x,y in zip(a,b)]
    total=sum(r*abs(h) for r,h in zip(radii,delta))
    n=max(2,math.ceil(total/.002))
    for iteration in range(3):
        if n>8192:
            break
        world=math.inf; arm=math.inf
        for first in range(0,n,2000):
            last=min(n,first+2000)
            loc=[[x+(k/n)*h for x,h in zip(a,delta)] for k in range(first,last+1)]
            if first==0: loc[0]=a
            if last==n: loc[-1]=b
            result=native.request('%s_l%02d_i%d_%04d'%(label,i,iteration,first),'verify_references',reference_positions=loc)
            if not api.ispass(result['verified']):
                return dict(qualified=False,reason='ORIGINAL_FCL_INTERIOR_STATE_REJECTED',failed_block_first=first)
            world=min(world,float(result['min_world_distance_m']));arm=min(arm,float(result['min_self_distance_m']))
        motion=total/(2*n)
        lower_world=world-motion-1e-8; lower_self=arm-2*motion-1e-8
        if min(lower_world,lower_self)>0:
            return dict(qualified=True, intervals=n,sample_count=n+1,sample_min_world_m=world,sample_min_self_m=arm,
                point_motion_upper_m=motion,continuous_world_lower_m=lower_world,continuous_self_lower_m=lower_self)
        n*=2
    return dict(qualified=False,reason='FCL_BETWEEN_SAMPLE_BOUND_INCONCLUSIVE_WITHIN_REGISTERED_8192_INTERVALS')


def child(label):
    assert os.environ['INTEGRATED_SANDBOX']=='1'
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    spec=read(ROOT/'configs'/('native_routes_'+label+'.json'))
    src=read(SOURCE)
    api=loadmod('original_native',MOD)
    radii=loadmod('immutable_range_bound',RADIUS).joint_radii(src['robot_named_qpos'])
    native=api.Native(SimpleNamespace(native=EXE,root=PARENT,config=CONF),MODEL,SOURCE,out)
    t=native.request('start','check')
    assert api.ispass(t['start_valid']) and api.ispass(t['valid']) and t['source_sha256']==sha(SOURCE)
    positions={**{'start':src['qpos'][:6]},**spec['positions']}
    tested={}
    for name,q in positions.items():
        record=native.request('endpoint_'+name,'query_endpoint_pairs',positions=q)
        valid=api.ispass(record['endpoint_valid'])
        raw=record['world_pair_distances'] or []; selfpairs=record['self_pair_distances'] or []
        grouped={}
        for link in ('Grasp_base','Link7','Link8'):
            for kind,pairs in [('world',raw),('self',selfpairs)]:
                rows=[r for r in pairs if link in (r['a'],r['b'])]
                if rows:
                    nearest=min(rows,key=lambda z:float(z['distance_m']))
                    grouped[link+'_'+kind]=dict(a=nearest['a'],b=nearest['b'],distance_m=float(nearest['distance_m']))
        tested[name]=dict(valid=valid,arm_rad=q,finger_positions_m=src['qpos'][6:8],finger_ctrl_m=src['ctrl'][6:8],
            mechanical_limits=api.ispass(record['within_mechanical_bounds']),
            world_min_m=float(record['world_min_m']),self_min_m=float(record['self_min_m']),
            closest_world_pair=[record['world_min_a'],record['world_min_b']],endpoint_contacts=record['endpoint_contacts'] or [],
            dedicated_mesh_distances=grouped,all_readonly_pairs=ref(out/('endpoint_'+name+'_result.json')))
    save(out/'endpoints.json',tested)
    edges=[]
    for k,(begin,end) in enumerate(spec['edges']):
        key='p%02d_%s_to_%s'%(k,begin,end)
        row=dict(begin=begin,end=end,accepted=False)
        if not (tested[begin]['valid'] and tested[end]['valid']):
            row['reject_reason']='ORIGINAL_FCL_ENDPOINT_REJECTED'
        else:
            params=dict(goal=positions[end],planning_time_sec=5.,velocity_scaling=.15,acceleration_scaling=.2)
            if begin!='start':params['anchor_start']=positions[begin]
            plan=native.request(key,'plan' if begin=='start' else 'plan_post_anchor',**params)
            row.update(native_receipt=ref(out/(key+'_result.json')),original_start=plan['start_valid'],original_goal=plan['goal_valid'],original_solved=plan['solved'])
            if not api.ispass(plan['solved']):
                row['reject_reason']='ORIGINAL_RRTCONNECT_NO_EXACT_SOLUTION'
            else:
                points=api.normalize_trajectory(plan)
                assert points[0]['positions']==positions[begin] and points[-1]['positions']==positions[end]
                legs=[]
                for i,(u,v) in enumerate(zip(points,points[1:])):
                    legs.append(path_bound(api,native,out,key,i,u['positions'],v['positions'],radii))
                row.update(waypoints=len(points),IPTP_duration_s=points[-1]['time_from_start_sec'],
                    dense_postcheck_count=int(plan['dense_postcheck_count']),bounded_linear_geodesics=legs,accepted=all(x['qualified'] for x in legs))
                if not row['accepted']:row['reject_reason']='GEOMETRIC_PATH_BOUND_UNPROVEN'
        edges.append(row)
        save(out/(key+'_decision.json'),row)
    save(out/'route_summary.json',dict(endpoints=tested,edges=edges,full_measured_source=ref(SOURCE),
        joint_radii_upper_m=radii,planning_only=True,physical_motion_permitted=False,physics_steps=0,
        scope='native retimed points and continuous geometry of the OMPL linear joint-space path on fixed surveyed fingers and same measured world; no commanded servo trajectory'))


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('mode',choices=['launch','child']);parser.add_argument('label')
    a=parser.parse_args()
    if a.mode=='launch':
        launch(a.label)
    else:
        child(a.label)

