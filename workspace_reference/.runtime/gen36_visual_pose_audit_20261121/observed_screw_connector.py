"""Estimate finite screw axes of recorded wrist-camera motion in the fixed board frame.

Re-evaluates archived evidence only. A camera-frame change cancels in the
spatial motion B1 @ inv(B0), where B is the pose of the camera in the board.
"""
import argparse
import hashlib
import itertools
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

MAINT = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
N = MAINT/'gen36_board_resume_real_a03'
OUT = N/'screw_geometry'
sys.path.insert(0,str(MAINT/'gen36_handeye_refit_crosscheck_20261121_a01/inputs'))
from compare_frozen_pairs import MODELS, metric, sha, OPT

LEGS = {'J2_out': (2,1,4), 'J2_return': (2,5,8), 'J1_out': (1,15,17),
        'J1_return': (1,18,20), 'J3_out': (3,21,24), 'J3_return': (3,25,28)}
SOURCES = {}

def load(path):
    SOURCES[str(path)] = sha(path)
    return json.loads(path.read_bytes())

def norm(v):
    return np.linalg.norm(v, axis=-1)

def unit(v):
    lengths = norm(v)
    assert (lengths > 1e-6).all()
    return v / lengths[...,None]

def dot(a,b):
    return np.sum(a*b,axis=-1)

def sp(v):
    return dict(zip(['min','p05','median','p95','max'], np.percentile(v,[0,5,50,95,100]).tolist()))

def inv(T):
    r=np.swapaxes(T[..., :3,:3],-1,-2)
    rt=-np.einsum('...ij,...j->...i',r,T[..., :3,3])
    a=np.broadcast_to(np.eye(4),T.shape).copy()
    a[..., :3,:3]=r
    a[..., :3,3]=rt
    return a

def screw(D, sign, origin):
    D=np.reshape(D,(-1,4,4))
    R=D[:,:3,:3]
    rv=Rotation.from_dcm(R).as_rotvec() if not hasattr(Rotation,'from_matrix') else Rotation.from_matrix(R).as_rotvec()
    theta=norm(rv)
    assert (theta>np.deg2rad(0.5)).all()
    axis=unit(rv)
    t=D[:,:3,3] + (R - np.eye(3))@origin
    slip=dot(t,axis)
    t=t-slip[:,None]*axis
    offset=(t+np.cross(axis,t)/np.tan(theta[:,None]/2))/2
    center=origin+offset
    np.testing.assert_allclose(np.einsum('nij,nj->ni',np.eye(3)-R,offset),t,atol=2e-10)
    return {'a':sign*axis,'c':center,'slip_mm':sign*slip*1000,'theta_deg':np.degrees(theta)}

def qa(side):
    return np.asarray(side['q_rad'])[:6]

def make_leg(first,last,j,origins,fks):
    a,b=first['sides'][0],last['sides'][1]
    delta=np.degrees(qa(b)-qa(a));sign=np.sign(delta[j-1])
    assert abs(delta[j-1])>2.
    lines={}; clouds={}
    for key in origins:
        if key in fks:
            B0,B1=fks[key](qa(a)),fks[key](qa(b))
            D=B1@inv(B0)
            cloud=D
        else:
            c0,c1=np.asarray(a[key]),np.asarray(b[key])
            D=inv(c1)@c0
            cf0,cf1=[np.asarray([r[key] for r in s['frames']]) for s in (a,b)]
            cloud=(inv(cf1)[:,None]@cf0[None]).reshape(-1,4,4)
        lines[key]=screw(D,sign,origins[key])
        clouds[key]=screw(cloud,sign,origins[key])
    return lines,clouds,delta

def connector(ls,origin,height):
    j1,j2,j3=ls
    assert np.all(dot(j2['a'],j3['a'])>0)
    n=unit(j2['a']+j3['a'])
    along=[]
    for j in (j2,j3):
        dist=(height-dot(j['c']-origin,n))/dot(j['a'],n)
        along.append(j['c']+dist[:,None]*j['a'])
    connector=along[1]-along[0]
    v=unit(j1['a']-dot(j1['a'],n)[:,None]*n)
    return {'angle_deg':np.degrees(np.arctan2(dot(n,np.cross(v,connector)),dot(v,connector))),
            'spacing_mm':norm(connector)*1000,'inter_axis_deg':np.degrees(np.arccos(np.clip(dot(j2['a'],j3['a']),-1,1)))}

def true_urdf_axes(fk,q):
    T=np.eye(4); d={}
    for A,index,local in fk.chain:
        T=T@A
        if index is not None:
            d[index+1]={'a':(T[:3,:3]@local)[None],'c':T[None,:3,3].copy()}
            T[:3,:3]=T[:3,:3]@metric.rotation(local,q[index])
    return d

def mapped_line(line,D):
    rot=D[:3,:3]
    return dict(a=line['a']@rot.T,c=line['c']@rot.T+D[:3,3])

def yaw_maps(key,j1,inputs,fks):
    before,after=inputs[15]['sides'][0],inputs[20]['sides'][1]
    if key in fks:
        p0=fks[key](qa(before))
        p1=fks[key](qa(after))
    else:
        p0,p1=[inv(np.asarray(s[key])) for s in (before,after)]
    encoder_angle=qa(after)[0]-qa(before)[0]
    axis=j1['a'][0]
    rotation=metric.rotation(axis,-encoder_angle)
    around=np.eye(4)
    around[:3,:3]=rotation
    around[:3,3]=(np.eye(3)-rotation)@j1['c'][0]
    return {'observed_inverse':p0@inv(p1),'encoder_inverse':around}

def plain(d):
    return {k:[float(x) for x in np.array(v).ravel()] for k,v in d.items()}

def run(path, limit, amended):
    plan=load(OUT/'frozen_plan.json')
    assert plan['legs']['J3+/-']==[[21,24],[25,28]]
    leg_specs=dict(LEGS)
    if amended:
        extension=load(OUT/'j3_leg_amendment.json')
        assert extension['original_plan_sha256']==sha(OUT/'frozen_plan.json') and extension['s21_excluded']
        assert extension['legs']=={'J3_out':[3,22,24],'J3_return':[3,25,27]}
        leg_specs.update(extension['legs'])
    zero=load(N/'native_depth_s01.json')['sides'][0]
    origins={k:inv(np.array(zero[k]))[:3,3] for k in ['pnp','depth_pose']}
    fks={}
    for k,(u,h,x,hx) in MODELS.items():
        assert sha(u)==h and sha(x)==hx
        SOURCES[str(u)]=h;SOURCES[str(x)]=hx
        fks[k]=metric.MetricFk(u.read_text())
        origins[k]=(fks[k](qa(zero))@metric.handeye(x)[0]@OPT)[:3,3]
    stats={};lines={};clouds={}; all_inputs={}
    for name,(j,first,last) in leg_specs.items():
        if last>limit:continue
        steps=[]
        for i in range(first,last+1):
            entry=load(N/('native_depth_s%02d.json'%i))
            directory=MAINT/entry['step']
            t=load(directory/'terminal.json')
            assert t['status']=='completed' and t['archive_writer']['archive_complete'] and t['commands_published']==1
            assert SOURCES[str(directory/'terminal.json')]==entry['sources'][str(directory/'terminal.json')]
            p=load(directory/'proposal.json')
            assert p['joint']==j
            steps.append(entry);all_inputs[i]=entry
        line,cloud,delta=make_leg(steps[0],steps[-1],j,origins,fks)
        prec={}
        for k,lc in cloud.items():
            a,c=line[k]['a'][0],line[k]['c'][0]
            prec[k]={'axis_angle_to_central_deg':sp(np.rad2deg(np.arccos(np.clip(lc['a']@a,-1.,1.)))),
                     'nearest_point_to_central_mm':sp(norm(lc['c']-c)*1000),'slip_mm':sp(lc['slip_mm']),'n':len(lc['a'])}
        stats[name]={'first':first,'last':last,'q0_deg':np.degrees(qa(steps[0]['sides'][0])).tolist(),
                     'q1_deg':np.degrees(qa(steps[-1]['sides'][1])).tolist(),'delta_deg':delta.tolist(),
                     'line':{k:plain(v) for k,v in line.items()},'empirical_spread':prec}
        lines[name]=line;clouds[name]=cloud
    reversals={}
    for j in (1,2,3):
        names=['J%d_%s'%(j,s) for s in ['out','return']]
        if not all(k in lines for k in names):continue
        reversals[str(j)]={}
        for key in origins:
            a,b=[lines[n][key] for n in names]
            reversals[str(j)][key]={'axis_disagreement_deg':float(np.degrees(np.arccos(np.clip(dot(a['a'],b['a'])[0],-1,1)))),
                                    'nearest_point_difference_mm':float(norm(a['c']-b['c'])[0]*1000)}
    ref={}
    for k,fk in fks.items():
        ref[k]={}
        for j3 in ['J3_out','J3_return']:
            q=(np.deg2rad(stats[j3]['q0_deg'])+np.deg2rad(stats[j3]['q1_deg']))/2 if j3 in stats else qa(zero)
            ideal=true_urdf_axes(fk,q)
            ref[k][j3]=plain(connector([ideal[j] for j in (1,2,3)],origins[k],0))
    rng=np.random.default_rng(70123)
    answers=[]
    for triple in itertools.product(*[['J%d_%s'%(j,s) for s in ('out','return') if 'J%d_%s'%(j,s) in lines] for j in (1,2,3)]):
        row={'legs':triple,'models':{}}
        for k in origins:
            estimates=connector([lines[t][k] for t in triple],origins[k],0)
            height={str(h):plain(connector([lines[t][k] for t in triple],origins[k],h/1000)) for h in [-100,100]}
            cloud=[]
            for t in triple:
                c=clouds[t][k];ix=rng.integers(len(c['a']),size=4096)
                cloud.append({n:vals[ix] for n,vals in c.items()})
            draws=connector(cloud,origins[k],0)
            row['models'][k]={'point':plain(estimates),'axial_section_sensitivity_mm':height,
                              'within_frame_spread':{n:sp(v) for n,v in draws.items()}}
            aligned={}
            for mode,D in yaw_maps(k,lines[triple[0]][k],all_inputs,fks).items():
                corrected=[lines[t][k] for t in triple[:2]]+[mapped_line(lines[triple[2]][k],D)]
                c=connector(corrected,origins[k],0)
                aligned[mode]={'point':plain(c),'change_from_unadjusted_deg':float(c['angle_deg'][0]-estimates['angle_deg'][0]),'transform':D.tolist()}
            row['models'][k]['yaw_return_sensitivity']=aligned
        answers.append(row)
    for row in answers:
        row['observed_minus_deployed_angle_deg']={k:row['models'][k]['point']['angle_deg'][0]-
            row['models']['deployed']['point']['angle_deg'][0] for k in ('pnp','depth_pose')}
    out=dict(plan_sha256=sha(OUT/'frozen_plan.json'),canonical_axes=stats,out_and_back=reversals,
             ideal_urdf_predictions=ref,frame_origins={k:v.tolist() for k,v in origins.items()},measurements=answers,
             unavailable_legs=[l for l in LEGS if l not in lines],input_sha256=SOURCES,code_sha256=sha(Path(__file__)),
             caveats=['Axes fixed in each physical camera/board world; reference origin at camera optical center at S01. Model finite motions evaluated using all measured encoder changes and own model handeye only to set the plane reference; ideal parallel axes are reference-independent.',
                      'Endpoint-frame combinations within a single visit share its true physical pose. They are repeated-frame sensitivity, not independent experiments or confidence intervals. Mixed motions and q1/q2 drift must be assessed.',
                      'Optical translation uses fixed printed board dimensions for RGB and may inherit them in depth pose construction. D405 calibration, board rigidity and optical properties are shared. Board movement invalidates result.'])
    with path.open('x') as f:json.dump(out,f,indent=2,allow_nan=False)
    print('legs',list(stats))
    print('return',json.dumps(reversals))
    print('angles',[(r['legs'],[(k,round(v['point']['angle_deg'][0],4),round(v['point']['spacing_mm'][0],4)) for k,v in r['models'].items()]) for r in answers])
if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--through',type=int,required=True);ap.add_argument('--amended-j3',action='store_true');ap.add_argument('path',type=Path)
    args=ap.parse_args();run(args.path,args.through,args.amended_j3)
