"""Bound inter-sample clearance on the two native OMPL joint-geodesic segments.
There is no command interpolation, post-settle pose, or dynamic claim here.
"""
import argparse
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import struct
import subprocess
import sys
from types import SimpleNamespace
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]
PARENT=ROOT.parent/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
MODEL=PARENT/'models/frozen_scene/model.xml'
URDF=PARENT/'models/research/observed_state_measured_camera_collision.urdf'
API=PARENT/'source_snapshot/native/pilot01_readonly.py'
WORK=ROOT/'source_snapshot/native_platform'
HERE=Path(__file__).resolve()
CFG=ROOT/'configs/native_selected_linear_path_bound.json'
ROSTER=ROOT/'configs/native_roster_selected_AB.json'


def read(p):
    return json.loads(p.read_bytes())


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def save(p, obj):
    with p.open('x',encoding='utf-8') as f:
        json.dump(obj,f,ensure_ascii=False,allow_nan=False,indent=2)
        f.write('\n')


def length(origin):
    return math.sqrt(sum(float(v)**2 for v in origin.split()))


def joint_radii(qfinger):
    root=ET.parse(str(URDF)).getroot()
    links={}
    for link in root.findall('link'):
        maximum=0.
        for geom in link.findall('collision'):
            mesh=geom.find('geometry/mesh')
            if mesh is None:
                raise ValueError('unexpected nonmesh collision object')
            assert not mesh.get('scale') or [float(v) for v in mesh.get('scale').split()]==[1.,1.,1.]
            name=Path(mesh.get('filename')).name
            raw=(MODEL.parent/'assets'/name).read_bytes()
            nt,=struct.unpack_from('<I',raw,80)
            assert 84+50*nt==len(raw)
            extent=0.
            for i in range(nt):
                for n in range(3):
                    xyz=struct.unpack_from('<fff',raw,84+50*i+12*(1+n))
                    extent=max(extent,math.sqrt(sum(k*k for k in xyz)))
            origin=geom.find('origin')
            maximum=max(maximum,extent+(length(origin.get('xyz','0 0 0')) if origin is not None else 0.))
        links[link.get('name')]=maximum
    tree={}
    child={}
    for j in root.findall('joint'):
        a=j.find('parent').get('link'); b=j.find('child').get('link')
        origin=j.find('origin')
        lever=length(origin.get('xyz','0 0 0')) if origin is not None else 0.
        if j.get('type')=='prismatic':
            lever+=abs(qfinger[j.get('name')])
        tree.setdefault(a,[]).append((b,lever))
        child[j.get('name')]=b
    def bound(link):
        return max([links[link]]+[offset+bound(b) for b,offset in tree.get(link,[])])
    return [bound(child['Joint%d'%i]) for i in range(1,7)]


def prepare():
    joint=read(ROOT/'configs/native_static_initial.json')['robot_named_qpos']
    planner=ROOT/'plans/native_selected_AB'
    segments=[]
    for i,n in enumerate([1024,256]):
        result=planner/('03_segment_'+str(i)+'_result.json')
        data=read(result)
        assert data['solved']=='true' and len(data['points'])==2
        segments.append(dict(id=i,result=str(result),source_sha256=sha(result),intervals=n,
            q0=[float(x) for x in data['points'][0]['positions']],q1=[float(x) for x in data['points'][1]['positions']]))
    save(CFG,dict(scope='unexecuted native piecewise linear OMPL joint geometry in fresh t=0 world',segments=segments,
        joint_radii_upper_bounds_m=joint_radii(joint),floating_allowance_m=1e-8,
        formula='an interval point is at most 0.5/n in path parameter from its nearest sample. Any robot point moves by <=sum_i r_i * abs(Delta q_i) * 0.5/n. For self distances double the bound. r_i is the largest link-subtree upper bound using original URDF offsets, static prismatic extensions and maximum norm of all collision STL vertices.'))
    roster=read(ROSTER)['canonical_source_sha256']
    for p in [HERE,CFG]+[Path(x['result']) for x in segments]:
        roster[str(p)]=sha(p)
    manifest=ROOT/'configs/native_roster_selected_linear_bound.json'
    save(manifest,dict(canonical_source_sha256=roster))
    env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1'}
    env.pop('PYTHONPATH',None)
    cmd=[sys.executable,'-B','-m','simulation_validation.isolation','run','--output',str(ROOT/'plans/native_selected_linear_bound'),
        '--source-manifest',str(manifest),'--storage-backend','ssd','--cpus',str(min(os.sched_getaffinity(0))),
        '--timeout-sec','100','--',str(HERE),'child']
    with (ROOT/'plans/native_selected_linear_bound_launch.json').open('xb') as log:
        subprocess.run(cmd,cwd=WORK,env=env,stdout=log,stderr=subprocess.STDOUT,timeout=115,check=True)


def child():
    assert os.environ['INTEGRATED_SANDBOX']=='1'
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    module=importlib.util.spec_from_file_location('original_native_pilot',str(API))
    api=importlib.util.module_from_spec(module)
    module.loader.exec_module(api)
    query=read(ROOT/'configs/native_query_selected_AB.json')
    native=api.Native(SimpleNamespace(native=ROOT/'source_snapshot/native_build/native_static',root=PARENT,config=Path(query['native_config'])),
        MODEL, ROOT/'configs/native_static_initial.json',out)
    cfg=read(CFG); rows=[]
    for s in cfg['segments']:
        n=s['intervals']; start=s['q0']; end=s['q1']; delta=[b-a for a,b in zip(start,end)]
        refs=[[a+(k/n)*h for a,h in zip(start,delta)] for k in range(n+1)]
        refs[0]=start; refs[-1]=end
        result=native.request('segment_'+str(s['id']),'verify_references',reference_positions=refs)
        ok=api.ispass(result.get('verified'))
        bound=sum(r*abs(h) for r,h in zip(cfg['joint_radii_upper_bounds_m'],delta))/(2*n)
        eps=cfg['floating_allowance_m']
        if ok:
            world=float(result['min_world_distance_m']); arm=float(result['min_self_distance_m'])
            rows.append(dict(segment=s['id'],samples=n+1,all_samples_pass=True,world_sample_min_m=world,
                self_sample_min_m=arm,max_point_motion_to_nearest_sample_m=bound,
                world_continuous_lower_bound_m=world-bound-eps,self_continuous_lower_bound_m=arm-2*bound-eps,
                continuous_fcl_geometry_certified=world>bound+eps and arm>2*bound+eps))
        else:
            rows.append(dict(segment=s['id'],all_samples_pass=False,continuous_fcl_geometry_certified=False))
    save(out/'continuous_result.json',dict(segments=rows,scope=cfg['scope'],dynamic_permission=False,physics_steps=0))


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('mode',choices=['prepare','child'])
    args=parser.parse_args()
    if args.mode=='prepare':
        prepare()
    else:
        child()

