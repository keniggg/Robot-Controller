"""Cross-check five frozen joint-offset models without fitting to any corridor frame."""
import argparse
import json
import os
from pathlib import Path

import numpy as np

from fixed_board_corridor_drift import MODELS,N,SerialUrdfFk,digest,get_station,load,pose_delta

FIXED={'J2_J4_skew_all_four_median':'fd39f11921c2b542b1d9afbee1bb487aae21eb9749f82b99e0d18c5e1f61c393',
       'all_eight_matched_yaw_removed_median':'ebca1dc241d9d774f5687d2b18e3962192016a6b9781873c534d74a5425038fb'}

def models():
    out={'deployed':np.zeros(6)};files={}
    for method,h in FIXED.items():
        path=N/('physical_offsets_'+method+'_regression.json');assert digest(path)==h
        files[str(path)]=h;cases=load(path)['cases']
        for modality in MODELS:
            z=np.asarray(cases[modality+'_original_handeye']['diagnostic_parameters'])
            assert z.shape==(10,) and all(z[:6]==0) and all(z[8:]==0)
            offset=np.zeros(6);offset[1:5]=z[6:10]
            out[method+'__'+modality]=offset
    assert len(out)==5
    return out,files

def evaluate(stations):
    ref=stations[0];assert ref['id']=='gen36_board_a03_s27_j3/post'
    variants,files=models()
    fk=SerialUrdfFk((ref['source']/'robot_description.urdf').read_text(),['Joint%d'%j for j in range(1,7)])
    records={}
    for name,off in variants.items():
        faces=[]
        for s in stations:
            np.testing.assert_allclose(ref['X'],s['X'],atol=1e-9,rtol=0)
            now=fk(s['q']+np.deg2rad(off))@s['X']
            visual={m:np.linalg.solve(s['C'],s['B'][m]) for m in MODELS}
            faces.append({m:now@visual[m] for m in MODELS})
        # Use only measured reference S27 to express candidate in the same base frame.
        # Center norms and normal-angle magnitudes equal those relative to the candidate's own S27.
        alignment={m:ref['B'][m]@np.linalg.inv(faces[0][m]) for m in MODELS}
        rows=[]
        for s,poses in zip(stations,faces):
            scores={}
            for m in MODELS:
                aligned=alignment[m]@poses[m]
                scores[m]=pose_delta(ref['B'][m],aligned)
                raw=pose_delta(faces[0][m],poses[m])
                assert abs(scores[m]['center_norm_mm']-raw['center_norm_mm'])<1e-7 and abs(scores[m]['normal_angle_deg']-raw['normal_angle_deg'])<1e-7
                if name=='deployed':
                    np.testing.assert_allclose(aligned,s['B'][m],atol=1e-9,rtol=0)
            rows.append(dict(station=s['id'],measured_q_deg=np.degrees(s['q']).tolist(),measurements=scores))
        records[name]=dict(offsets_deg_J1_to_J6=off.tolist(),station_rows=rows)
    return dict(conditional_models=records,parameter_sources=files,
        station_sources={k:v for s in stations for k,v in s['sha256'].items()},code_sha256=digest(Path(__file__)),
        shared_module_sha256=digest(Path(__file__).with_name('fixed_board_corridor_drift.py')),
        interpretation='J2/J3 offsets frozen before corridor. Both RGB and depth estimates scored for every variant. All use same deployed hand-eye and registered rigid reference at physical S27. No corridor fitting, best-model selection or production gate result; S27 was also used in model development; later corridor stations are new exposures, same board and apparatus.')
if __name__=='__main__':
    assert os.environ.get('ROS_MASTER_URI','http://127.0.0.1:1')=='http://127.0.0.1:1'
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('out',type=Path);p.add_argument('posts',type=Path,nargs='+')
    args=p.parse_args();stations=[get_station(s,1) for s in args.posts];result=evaluate(stations)
    with args.out.open('x') as h:json.dump(result,h,indent=2,allow_nan=False,ensure_ascii=False)
    for name,case in result['conditional_models'].items():
        row=case['station_rows'][-1]
        print(name,row['station'],[(k,round(x['center_norm_mm'],3),round(x['normal_angle_deg'],3)) for k,x in row['measurements'].items()])
