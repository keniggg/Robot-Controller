"""Compare outward/return finite rotation axes at measured poses with both URDFs.

Matrices C = optical_from_board. Space rotation of camera in fixed board basis is
C_end.T @ C_start. For FK = base_from_tool, use FK_end @ FK_start.T.
Canonicalize with the sign of the actual edited encoder delta. Inter-axis angles
within each basis can then be compared without aligning board and base frames.
"""
import argparse
import itertools
import json
import sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

MAINT=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
N=MAINT/'gen36_board_resume_real_a03'
sys.path.insert(0,str(MAINT/'gen36_handeye_refit_crosscheck_20261121_a01/inputs'))
from compare_frozen_pairs import MODELS, metric, sha

LEGS=[('J2_out',2,1,4),('J2_return',2,5,8),
      ('J4_out',4,9,11),('J4_return',4,12,14),
      ('J1_out',1,15,17),('J1_return',1,18,20)]

def angle_dot(cosine):
    return np.rad2deg(np.arccos(np.clip(cosine,-1.,1.)))

def axis_vec(matrices,direction):
    v=metric.from_matrix(matrices).as_rotvec()
    n=np.linalg.norm(v,axis=-1,keepdims=True)
    assert (n>np.radians(0.5)).all()
    return direction*v/n

def avg(q):
    q=np.asarray(q)
    return metric.matrix(metric.rotation_mean(metric.from_matrix(q)))

def span(v):
    p=np.percentile(v,[0,5,50,95,100])
    return dict(zip(['min','p05','median','p95','max'],p.tolist()))

def main(out_filename):
    files={}
    def load(i):
        p=N/('native_depth_s%02d.json'%i)
        files[str(p)]=sha(p)
        return json.loads(p.read_text())
    models={}
    for name,(p,h,_,_) in MODELS.items():
        assert sha(p)==h
        files[str(p)]=h
        models[name]=metric.MetricFk(p.read_text())
    leg_axes={};clouds={};legs={}
    for name,j,first,last in LEGS:
        if not all((N/('native_depth_s%02d.json'%k)).is_file() for k in range(first,last+1)):
            continue
        sub=[load(k) for k in range(first,last+1)]
        for k,s in enumerate(sub,first):
            d=MAINT/s['step']
            t=json.loads((d/'terminal.json').read_text())
            expected=next((v for p,v in s['sources'].items() if p.endswith('/terminal.json')))
            assert sha(d/'terminal.json')==expected and t['status']=='completed' and t['commands_published']==1
            git=json.loads((d/'proposal.json').read_text());assert git['joint']==j
        a,b=sub[0]['sides'][0],sub[-1]['sides'][1]
        qa,qb=[np.array(s['q_rad'])[:6] for s in [a,b]]
        delta=np.degrees(qb-qa)
        direction=np.sign(delta[j-1])
        assert abs(delta[j-1])>2
        axes={};cloud={};evidence={}
        for key in ['pnp','depth_pose']:
            r0,r1=[np.array([r[key] for r in s['frames']])[:,:3,:3] for s in (a,b)]
            relative=(r1.transpose(0,2,1)[:,None]@r0[None]).reshape(-1,3,3)
            cloud[key]=axis_vec(relative,direction)
            arot=avg(r1).T@avg(r0)
            axes[key]=axis_vec(arot,direction)
            evidence[key]=dict(n=[len(r0),len(r1)],positive_axis_in_board=axes[key].tolist(),finite_turn_deg=float(np.degrees(np.linalg.norm(metric.from_matrix(arot).as_rotvec()))),
                               axis_spread_deg=span(angle_dot(cloud[key]@axes[key])))
        for key,fk in models.items():
            relative=fk(qb)[:3,:3]@fk(qa)[:3,:3].T
            axes[key]=axis_vec(relative,direction)
            evidence[key]=dict(positive_axis_in_base=axes[key].tolist(),
                               finite_turn_deg=float(np.degrees(np.linalg.norm(metric.from_matrix(relative).as_rotvec()))))
        legs[name]=dict(first=first,last=last,changed_joint=j,q0_deg=np.degrees(qa).tolist(),q1_deg=np.degrees(qb).tolist(),
                         delta_deg=delta.tolist(),turn=evidence)
        leg_axes[name]=axes;clouds[name]=cloud
    pairs=[]
    for (left,aa),(right,bb) in itertools.combinations(leg_axes.items(),2):
        angles={k:float(angle_dot(a@bb[k])) for k,a in aa.items()}
        raw={k:span(angle_dot(data@clouds[right][k].T).ravel()) for k,data in clouds[left].items()}
        pairs.append(dict(legs=[left,right],angle_deg=angles,all_endpoint_combinations_deg=raw))
    result=dict(scope=__doc__,legs=legs,axis_pairs=pairs,source_sha256=files,
                missing_legs=[name for name,*_ in LEGS if name not in legs],
                limits='Repeated frames share physical endpoints; percentile spreads show within-window repeatability only, not independent uncertainty. FK and vision both use actual measured endpoint orientations, including motion on unedited axes. Board fixed throughout assumed. Both visual estimators share camera model, RGB corner IDs and optics. Single-session result.')
    assert not Path(out_filename).exists()
    with Path(out_filename).open('x') as f:json.dump(result,f,indent=2,allow_nan=False)
    for p in pairs:print(p['legs'],{k:round(x,4) for k,x in p['angle_deg'].items()})
    print('covered',list(legs))

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('output',type=Path)
    main(p.parse_args().output)
