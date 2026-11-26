"""Isolated FCL probes, frozen field names, and interval proof inputs."""
import csv,gzip,math,os,json,sys,subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve().parent;sys.path.insert(0,str(HERE))
from cert_source import *
sys.path.insert(0,str(R/'scripts'))
from endpoint_native import query as native_query
FIELDS=['world','self','Link7_table','Link7_carton','Link8_table','Link8_carton']
FACT=np.array([1.,2.,1.,1.,1.,1.])
RAD=np.array(read(BASECERT/'summary.json')['joint_radius_m'])
NUM=1e-8;GOAL=.001
def scene_query(q6,nworker=1):
    q6=np.asarray(q6,dtype='d');assert q6.ndim==2 and q6.shape[1]==6
    q8=np.column_stack((q6,np.tile([-.025,.025],(len(q6),1))))
    def batch(pair):
        a,b=pair
        rows=native_query(q8[a:b],detailed=True);d=[];lim=[];pairs=[];contacts=[]
        for r in rows:
            dx=[float(r['world']),float(r['self'])]+[float(r['pairs'][k]) for k in FIELDS[2:]]
            d.append(dx);lim.append(r['bounds']=='true');pairs.append([r['world_a']+'/'+r['world_b'],r['self_a']+'/'+r['self_b']])
            contacts.append([[v['a'],v['b'],float(v['depth'])] for v in r['contacts'] or []])
        return d,lim,pairs,contacts
    blocks=[(i,min(i+512,len(q6))) for i in range(0,len(q6),512)]
    with ThreadPoolExecutor(min(max(1,nworker),3,len(blocks))) as ex: results=list(ex.map(batch,blocks))
    return (np.asarray(sum([i[0] for i in results],[])),np.asarray(sum([i[1] for i in results],[])),
            np.asarray(sum([i[2] for i in results],[])),sum([i[3] for i in results],[]))
def other(q6s):
    ex=[EXE_OTHER,URDF,SRDF,CFG,ASSETS,SOURCE];srcsha=sha(SOURCE);links={'Link%d'%i for i in range(1,7)}|{'Grasp_base','base_link'}
    objects={'diagnostic_target','carton_work_support','observed_support'}
    eligible={(k,o) for k in links for o in objects} - {('base_link','observed_support')}
    ok=sorted(eligible); ds=[]
    for k in range(0,len(q6s),32):
        chunk=q6s[k:k+32];batch=''.join(json.dumps(dict(operation='query_endpoint_pairs',source_sha256=srcsha,positions=q.tolist()))+'\n' for q in chunk)
        result=subprocess.run(list(map(str,ex)),input=batch,text=True,capture_output=True,check=True,timeout=160)
        rows=[json.loads(l[11:]) for l in result.stdout.splitlines() if l.startswith('SIM_RESULT ')]
        assert len(rows)==len(chunk)
        for x,q in zip(rows,chunk):
            assert x['source_sha256']==srcsha and x['hardware_connected']=='false' and x['ros_connections']=='0'
            pair={(y['a'],y['b']):float(y['distance_m']) for y in x['world_pair_distances']}
            assert eligible<=pair.keys()
            ds.append([pair[c] for c in ok])
    return np.array(ds),ok
def bounded_other(points,names,out,max_spatial_half=.004):
    # Actual measured fingers only affect the downstream finger bodies. Upstream pose is common.
    with np.load(SETS) as z:boxr=float(RAD@np.maximum(abs(z['lo']),abs(z['hi'])))
    records=[];queries=[];maprow=[]
    for k,(a,b) in enumerate(zip(points,points[1:])):
        dq=b-a;total=float(abs(dq)@RAD); n=max(1,int(np.ceil(total/(2*max_spatial_half))))
        for j in range(n):
            interval=(j/n,(j+1)/n);q=a+sum(interval)/2*dq
            queries.append(q);maprow.append((k,j,n,total/(2*n)))
    values,keys=other(queries)
    for (k,j,n,half),d,q in zip(maprow,values,queries):
        # For nonfinger moving links, this covers all four sets by their shared absolute radial upper bound.
        # base_link does not move; using the same motion bound for it is deliberately conservative.
        lower=d-half-boxr-NUM
        h=int(lower.argmin())
        records.append(dict(segment=names[k],a=j/n,b=(j+1)/n,q6=q.tolist(),minimum_nominal_m=float(d.min()),continuous_all_sets_lower_m=float(lower[h]),critical_pair=keys[h],motion_radius_m=half,all_error_radius_m=boxr))
    with (out/'other_link_pair_distances.npz').open('xb') as f:np.savez_compressed(f,sample_q6=queries,distance_m=values,nonfinger_link_object=np.array(keys))
    save(out/'other_certificates.json',dict(cells=records,moving_and_fixed_links=[str(k) for k in sorted(set(x[0] for x in keys))],all_measured_pairs=keys,nonfinger_global_lower_m=min(v['continuous_all_sets_lower_m'] for v in records),excluded_frozen_fixture_pair=['base_link','observed_support'],semantics='Global checks elsewhere still include fingers and self. This auxiliary covers Upstream bodies unaffected by actual vs nominal finger joints.'))
    return min(v['continuous_all_sets_lower_m'] for v in records)
def limits_interval(a,b,elo,ehi):
    from xml.etree import ElementTree as ET
    if not hasattr(limits_interval,'bounds'):
        r=ET.parse(URDF).getroot(); l=[r.find("joint[@name='Joint%d']/limit"%i) for i in range(1,7)]
        limits_interval.bounds=(np.array([float(j.get('lower')) for j in l]),np.array([float(j.get('upper')) for j in l]))
    lo,hi=limits_interval.bounds
    return float(min((np.minimum(a,b)+elo-lo).min(),(hi-np.maximum(a,b)-ehi).min()))
def lower(d,displace):
    v=d-FACT*displace-NUM
    v[2:]=np.maximum(v[2:],v[0]);return v
def deps():
    return [HERE/'cert_native.py',HERE/'cert_source.py',R/'scripts/endpoint_native.py',EXE,EXE_OTHER]

