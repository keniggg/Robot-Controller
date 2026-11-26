"""Read sealed RGB/depth observations. No ROS master, device, bag writes or fitting."""
import argparse
import hashlib
import itertools
import json
import math
import os
import sys
from pathlib import Path

import numpy as np

M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
N=M/'gen36_board_resume_real_a03'
WT=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0,str(WT/'src/alicia_flexible_grasp_supervisor/src'))
from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk

OPT=np.eye(4)
OPT[:3,:3]=[[0,0,1],[-1,0,0],[0,-1,0]]
MODELS=('pnp','depth_pose')
DEPLOYED='7812d6b69e854ed9f37b4e3cbd813ecd53dab3504065b2d04d287abc6fd852e0'
EYE='637701accca5eb5042075c213c5e00e9b189d3cd7788d916c8c06bf89f7b1a0c'
CENTER=np.array([.09,.0675,0.,1.])

def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def load(p):
    return json.loads(p.read_bytes())

def direction(a,b):
    return float(np.rad2deg(np.arctan2(np.linalg.norm(np.cross(a,b)),a@b)))

def pose_delta(A,B):
    d=((B-A)@CENTER)[:3]*1000
    n=A[:3,2]
    return dict(center_norm_mm=float(np.linalg.norm(d)),center_xyz_mm=d.tolist(),
                center_xy_norm_mm=float(np.linalg.norm(d[:2])),center_z_mm=float(d[2]),
                center_reference_board_normal_mm=float(d@n),normal_angle_deg=direction(n,B[:3,2]))

def stats(v):
    a=np.asarray(v).reshape(-1)
    return dict(count=a.size,p50=float(np.median(a)),p95=float(np.percentile(a,95)),
                rms=float(np.sqrt(np.mean(a**2))),maximum=float(np.max(a)))

def points(ids):
    ids=np.array(ids)
    assert ids.ndim==1 and np.issubdtype(ids.dtype,np.integer) and all((0<=ids)&(ids<88)) and len(set(ids))==len(ids)
    return np.stack([.015*(1+ids%11),.015*(1+ids//11),np.zeros_like(ids),np.ones_like(ids)],axis=1)

def reprojection(pose,points,pixels,K):
    cam=(points@pose.T)[:,:3]
    assert np.min(cam[:,2])>0
    pix=cam[:,:2]/cam[:,2,None]*K[:2]+K[2:]
    return np.linalg.norm(np.asarray(pixels)-pix,axis=1)

def get_station(path,which):
    doc=load(path); source=M/doc['step']
    geo=next(source.glob('*_post_hold_geometry.json')) if which else source/'baseline_geometry.json'
    urdf=source/'robot_description.urdf'
    checked=[geo,urdf,source/'terminal.json']
    for p in checked:
        assert digest(p)==doc['sources'][str(p)],p
    end=load(source/'terminal.json')
    assert end['status']=='completed' and end['commands_published']==1 and end['archive_writer']['archive_complete']
    proposal=load(source/'proposal.json')
    assert digest(urdf)==DEPLOYED==proposal['robot_description_sha256'] and proposal['handeye_sha256']==EYE
    g=load(geo); side=doc['sides'][which]; frames=side['frames']
    assert len(frames)>=8
    assert g['quality']['board_size']==[12,9] and g['quality']['square_length_m']==.015
    intr=g['camera_parameters']['runtime_profile']['geometry_intrinsics']
    assert intr['model']=='none' and not any(intr['coeffs'])
    K=np.array([intr['fx'],intr['fy'],intr['cx'],intr['cy']])
    fk=SerialUrdfFk(urdf.read_text(),['Joint%d'%j for j in range(1,7)])
    X=np.array(g['T_tool_camera'])@OPT
    q=np.array(side['q_rad'])
    np.testing.assert_allclose(q,g['accepted_positions_rad'][:6],rtol=0,atol=1e-10)
    np.testing.assert_allclose(fk(q),g['T_base_tool'],rtol=0,atol=1e-8)
    cam=fk(q)@X
    np.testing.assert_allclose(cam,side['T_base_optical'],rtol=0,atol=1e-8)
    B={m:cam@np.array(side[m]) for m in MODELS}
    detail=[]
    for frame in frames:
        s=frame['stamp_ns']; a,b=frame['joint_stamps']; q0,q1=np.array(frame['q_bracket'])
        assert a<=s<=b and a<b and max(s-a,b-s)<150000000
        assert len(frame['ids'])>=35 and frame['rgb_rms_px']<=1.5
        exposure_q=q0+(q1-q0)*((s-a)/(b-a))
        pts=points(frame['ids'])
        obs=np.array(frame['pixels'])
        self_r=float(np.sqrt(np.mean(reprojection(np.asarray(frame['pnp']),pts,obs,K)**2)))
        assert abs(self_r-frame['rgb_rms_px'])<1e-4,(self_r,frame['rgb_rms_px'])
        detail.append(dict(stamp=s,camera=fk(exposure_q)@X,observed=obs,points=pts,
                           provider=frame,spread_deg=float(np.degrees(np.max(abs(q1-q0)))),self_rms=self_r))
    return dict(id='%s/%s'%(source.name,'post' if which else 'pre'),source=source,geometry_file=geo,
                sha256={str(p):digest(p) for p in checked+[path,source/'proposal.json']},B=B,K=K,q=q,C=cam,
                frames=detail,profile=g['quality']['camera_model_fingerprint'],X=X,rejected=side['rejected'])

def compare(ref,station):
    B=station['B']
    comp={}
    for m in MODELS:
        predicted=ref['B'][m]
        errors=[]
        scatter=[]
        for row in station['frames']:
            projected=np.linalg.inv(row['camera'])@predicted
            errors.extend(reprojection(projected,row['points'],row['observed'],station['K']))
            scatter.append(pose_delta(B[m],row['camera']@np.array(row['provider'][m]))['center_norm_mm'])
        comp[m]=dict(**pose_delta(predicted,B[m]),base_center_xyz_m=(B[m]@CENTER)[:3].tolist(),
                     base_normal=B[m][:3,2].tolist(),reference_fixed_board_reprojection_px=stats(errors),
                     repeat_within_station_center_deviation_mm=stats(scatter))
    return dict(station=station['id'],reference=ref['id'],frame_count=len(station['frames']),rejected_count=len(station['rejected']),
                first_last_frame_ns=[station['frames'][i]['stamp'] for i in (0,-1)],
                actual_stationary_joints_deg=np.degrees(station['q']).tolist(),
                measured_delta_q_deg=np.degrees(station['q']-ref['q']).tolist(),
                rgb_self_fit_rms_px=stats([r['self_rms'] for r in station['frames']]),
                depth_spatial_holdout_p95_mm=stats([r['provider']['depth_spatial_holdout_abs_p95_mm'] for r in station['frames']]),
                max_joint_bracket_motion_deg=max(r['spread_deg'] for r in station['frames']),measurements=comp)

def evaluate(paths):
    stations=[get_station(p,s) for p,s in paths]
    ref=stations[0]; assert len({s['id'] for s in stations})==len(stations)
    for s in stations:
        assert ref['profile']==s['profile']
        np.testing.assert_allclose(ref['K'],s['K'],rtol=0,atol=1e-10)
        np.testing.assert_allclose(ref['X'],s['X'],rtol=0,atol=1e-9)
    rows=[compare(ref,s) for s in stations]
    pairs=[dict(a=a['id'],b=b['id'],measurements={m:pose_delta(a['B'][m],b['B'][m]) for m in MODELS})
           for a,b in itertools.combinations(stations,2)]
    return dict(reference=ref['id'],rows=rows,pairs=pairs,
                observed_center_drift_at_least_7mm_vs_reference={m:[r['station'] for r in rows[1:] if r['measurements'][m]['center_norm_mm']>=7.] for m in MODELS},
                inputs={k:v for s in stations for k,v in s['sha256'].items()},camera_profile=ref['profile'],
                interpretation='7 mm denotes the magnitude of a board-center displacement. The grasp gate instead evaluates depth planes at the task footprint; its pass/fail cannot be inferred from board-center norm, plane angle or pixel RMS. Shared camera, board geometry and corners limit modality independence. Station snapshots are indexed by real settled encoder readings. Within-window repeats estimate short-term measurement spread, not independent repeat trials. No hand-eye fit, model adjustment or hardware action.')
if __name__=='__main__':
    assert os.environ.get('ROS_MASTER_URI','http://127.0.0.1:1')=='http://127.0.0.1:1'
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('output',type=Path);p.add_argument('stations',nargs='+',help='PATH:0 (before) or PATH:1 (after); first item fixes the reference')
    args=p.parse_args(); paths=[]
    for token in args.stations:
        path,side=token.rsplit(':',1); assert side in ('0','1')
        paths.append((Path(path).resolve(),int(side)))
    result=evaluate(paths)
    result['code_sha256']=digest(Path(__file__))
    with args.output.open('x') as f:json.dump(result,f,indent=2,allow_nan=False,ensure_ascii=False)
    for r in result['rows']:
        print(r['station'],r['frame_count'],*[tuple(round(e[k],3) for k in ['center_norm_mm','normal_angle_deg']) for e in r['measurements'].values()])
