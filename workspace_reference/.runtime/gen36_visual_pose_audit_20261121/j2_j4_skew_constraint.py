"""Archived J2 and J4 skew-axis distance; conditional geometric estimates only."""
import json
import sys
from pathlib import Path
import itertools
import hashlib
import numpy as np
from scipy.optimize import brentq
import observed_screw_connector as sg

N=sg.N; OUT=sg.OUT; SOURCES={}

def load(path):
    source=path.read_bytes()
    SOURCES[str(path)]=hashlib.sha256(source).hexdigest()
    return json.loads(source)

def L24(j2,j4):
    normal=sg.unit(np.cross(j2['a'],j4['a']))
    return 1000*sg.dot(j4['c']-j2['c'],normal)

def main():
    cfg=load(OUT/'auxiliary_plan.json')
    initial=load(N/'native_depth_s01.json')['sides'][0]
    fk={};origins={k:sg.inv(np.array(initial[k]))[:3,3] for k in ('pnp','depth_pose')}
    for k,(path,sha,cam,h) in sg.MODELS.items():
        assert sg.sha(path)==sha and sg.sha(cam)==h
        SOURCES[str(path)]=sha;SOURCES[str(cam)]=h
        fk[k]=sg.metric.MetricFk(path.read_text())
        origins[k]=(fk[k](sg.qa(initial))@sg.metric.handeye(cam)[0]@sg.OPT)[:3,3]
    legs={};meta={}
    for k,(j,first,last) in {'J2_out':(2,1,4),'J2_return':(2,5,8),'J4_out':(4,9,11),'J4_return':(4,12,14)}.items():
        steps=[]
        for i in range(first,last+1):
            s=load(N/('native_depth_s%02d.json'%i));raw=sg.MAINT/s['step'];t=load(raw/'terminal.json');p=load(raw/'proposal.json')
            assert sg.sha(raw/'terminal.json')==s['sources'][str(raw/'terminal.json')]
            assert t['commands_published']==1 and t['status']=='completed' and t['archive_writer']['archive_complete']
            assert p['joint']==j
            steps.append(s)
        parts=sg.make_leg(steps[0],steps[-1],j,origins,fk)
        legs[k]=parts;meta[k]={'q_start':sg.qa(steps[0]['sides'][0]).tolist(),'q_end':sg.qa(steps[-1]['sides'][1]).tolist(),'delta_deg':parts[2].tolist()}
    answers=[];rng=np.random.default_rng(70123)
    for a,b in itertools.product(['J2_out','J2_return'],['J4_out','J4_return']):
        q=(np.asarray(meta[b]['q_start'])+meta[b]['q_end'])/2
        values={}
        for k in origins:
            pt=float(L24(legs[a][0][k],legs[b][0][k])[0]);z=[]
            for n in (a,b):
                cloud=legs[n][1][k];ii=rng.integers(len(cloud['a']),size=4096);z.append({key:v[ii] for key,v in cloud.items()})
            draws=L24(*z)
            values[k]={'L24_mm':pt,'draws_mm':sg.sp(draws)}
        def ideal(k,delta):
            joint=q.copy();joint[2]+=np.deg2rad(delta)
            axes=sg.true_urdf_axes(fk[k],joint)
            return float(L24(axes[2],axes[4])[0])
        for k in origins:
            if k in fk:
                values[k]['ideal_mm']=ideal(k,0.)
                values[k]['ideal_minus_finite_mm']=ideal(k,0.)-values[k]['L24_mm']
            else:
                def offset(x):
                    samples=np.array([ideal('deployed',d) for d in np.arange(-15.,16.)])
                    if not (np.diff(samples)<0.).all():raise ValueError('nonmonotonic')
                    if not samples[-1]<=x<=samples[0]:return None
                    return float(brentq(lambda d:ideal('deployed',d)-x,-15.,15.))
                v=values[k]
                v['conditional_q3_delta_deg']=offset(v['L24_mm'])
                v['q3_equivalent_p05_p95_deg']=[offset(v['draws_mm'][key]) for key in ['p95','p05']]
                v['finite_deployed_residual_mm']=v['L24_mm']-values['deployed']['L24_mm']
        answers.append({'legs':[a,b],'metrics':values})
    result={'legs':meta,'results':answers,'sources_sha256':SOURCES,'script_sha256':sg.sha(Path(__file__)),'support_script_sha256':sg.sha(Path(sg.__file__)),
            'plan':cfg,'physical_commands':0,'limitations':'Equivalent q3 zero assumes declared link lengths, twist, encoder scaling, board scale and intrinsic geometry. Four comparisons combine two physical joint excursions with their returns, not four statistically independent experiments.'}
    with (OUT/'j2_j4_skew_distance.json').open('x') as f:json.dump(result,f,indent=2,allow_nan=False)
    for x in answers:
        print(x['legs'], {k:(round(v['L24_mm'],3),v.get('conditional_q3_delta_deg'),v.get('q3_equivalent_p05_p95_deg'),v.get('ideal_minus_finite_mm')) for k,v in x['metrics'].items()})
if __name__=='__main__':main()
