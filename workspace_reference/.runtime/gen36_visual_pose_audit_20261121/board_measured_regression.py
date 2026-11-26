"""Evaluate corrections supplied by fixed-board geometry on frozen plane observations."""
import argparse
import hashlib
import json
import sys
import tarfile
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

BASE=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
N=BASE/'gen36_board_resume_real_a03'
PREV=BASE/'gen36_offline_resume_20261121_a02'
PRIOR=BASE/'gen36_handeye_refit_crosscheck_20261121_a01'
sys.path.insert(0,str(PRIOR/'inputs'))
from compare_frozen_pairs import EVID, MODELS, CENTER, OPT, metric, sha, scale_plane


def evaluate(input_file):
    measured=json.loads(input_file.read_text())
    assert measured['method'] in ('all_eight_matched_yaw_removed_median','J2_J4_skew_all_four_median')
    sources={str(input_file):sha(input_file)}
    def read(p):
        sources[str(p)]=sha(p)
        return json.loads(p.read_text())
    urdf,uh,eye,eh=MODELS['deployed']
    assert sha(urdf)==uh and sha(eye)==eh
    fk=metric.MetricFk(urdf.read_text())
    X0=metric.handeye(eye)[0]
    src=PREV/'refit_canonical_board.py'
    assert sha(src)=='207d665f641af73dd4844552ffae1fb9fbc0e74613ec9d83a0d7a4bccd75b8b3'
    # Replay the unchanged six-case scorer, including the original witness conversion.
    text=src.read_text()
    env=dict(globals(),**locals())
    exec(compile(text[text.index('audit=BASE/'):text.index('\nresults={}')],str(src),'exec'),env)
    score=env['score']
    baseline=read(PREV/'canonical_refit_results.json')['results']['unchanged']['regression']
    assert all(abs(r['max_mm']-baseline[k]['max_mm'])<1e-6 for k,r in score(np.zeros(10)).items())
    angles=read(N/'rotation_model/new_axis_complete_20.json')
    selected=[r for r in angles['axis_pairs'] if {x.split('_')[0] for x in r['legs']}=={'J1','J4'}]
    assert len(selected)==4
    model_shift=read(N/'rotation_model/result.json')['models']
    applied=float(sum(-s['equivalent_zero_shift_deg'] for s in model_shift if s['joint'] in [2,3]))
    # Positive/negative sign is independently determined from the two known XML
    # models. Do not choose a branch using any grasp-plane regression.
    def combined_offset(r,method):
        angle=r['angle_deg']
        return (angle[method]-angle['deployed'])*applied/(angle['archived_predecessor']-angle['deployed'])
    training=read(PREV/'manual_pixel_center_recompute.json')
    rows=[]
    for item in training['stations'][:4]:
        obs=read(Path(item['source']))
        q=np.array(next(r for r in obs['rows'] if r['qualified_rgb'])['accepted_before_q_rad'])[:6]
        t=np.asarray([r['T_optical_board_corrected'] for r in item['rows']])
        tmean=np.eye(4)
        tmean[:3,3]=np.median(t[:,:3,3],axis=0)
        tmean[:3,:3]=metric.matrix(metric.rotation_mean(metric.from_matrix(t[:,:3,:3])))
        rows.append(dict(q=q,C=OPT@tmean,fk=fk,group=('manual',),role='training'))
    for i in range(1,15):
        r=read(PREV/'canonical_c01_c35'/('station_c%02d.json'%i))
        rows.append(dict(q=np.array(r['q_rad']),C=np.array(r['T_camera_board']),fk=fk,group=('auto',),role='training'))
    cases={}
    for modality in ['pnp','depth_pose']:
        total=float(np.median([combined_offset(r,modality) for r in selected]))
        if measured['method']=='J2_J4_skew_all_four_median':
            source=Path(measured['skew_evidence'])
            assert sha(source)==measured['skew_sha256']
            values=[r['metrics'][modality]['conditional_q3_delta_deg'] for r in read(source)['results']]
            assert len(values)==4
            q2=total-float(np.median(values))
        else:
            q2=measured['relative_J2_correction_deg'][modality]
        z=np.zeros(10)
        z[6:8]=[q2,total-q2]
        # Secondary diagnostic uses the same 18 previously frozen board poses
        # for handeye only. No grasp output enters this fit.
        bounds=np.array([10,10,10,3,3,3])
        fit=least_squares(lambda h:metric.centered_residual(rows,X0,np.r_[h,z[6:]],.1),np.zeros(6),
                          bounds=(-bounds,bounds),jac='3-point',max_nfev=150,ftol=1e-10,xtol=1e-10,gtol=1e-10)
        assert fit.success
        for variant,h in [('original_handeye',np.zeros(6)),('conditional_handeye',fit.x)]:
            model=np.r_[h,z[6:]]
            scored=score(model)
            cases[modality+'_'+variant]=dict(diagnostic_parameters=model.tolist(),
                measured_sum_deg=total,measured_j2_deg=q2,inferred_j3_deg=total-q2,
                conditional_handeye_at_bounds=np.where(abs(h)>=bounds*.99)[0].tolist(),
                per_case=scored,all_six_pass=all(r['max_mm']<=7 for r in scored.values()))
    result=dict(meaning=__doc__,scope='Diagnostic propagation only; finite-axis geometry uncertainties persist. No hardware or deployment.',cases=cases,sources=sources)
    out=N/('physical_offsets_'+measured['method']+'_regression.json')
    with out.open('x') as f:json.dump(result,f,indent=2,allow_nan=False)
    for name,c in cases.items():
        print(name,[round(r['max_mm'],3) for r in c['per_case'].values()])


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('observed_offsets',type=Path)
    evaluate(ap.parse_args().observed_offsets)
