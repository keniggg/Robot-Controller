"""Offline current grasp vs archived real RGB board and encoder evidence."""
import hashlib
import json
import sys
from pathlib import Path
from collections import Counter
import numpy as np
import rosbag
from scipy.spatial.transform import Rotation

P=Path(__file__).resolve().parent
R=P.parents[2]
W=R/'.worktrees/protocol-v3-upgrade'
sys.path.insert(0,str(W/'src/alicia_flexible_grasp_supervisor/src'))
from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk
M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
G=M.parent/'grasp_records/20261124T070837.039727Z_84bbbd4570ae41a4a78f76cc45b73162'
A=M/'handeye_current_assembly_recalibration_20261124T053323520581Z/sources/handeye_current_wide_joint_20261124_a01'
pair=W/'.runtime/candidate_models/current_assembly_20261124_a01'
def load(p):return json.loads(p.read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
cand=load(A/'candidate_frozen.json')
ident=load(pair/'pair_manifest.json')['pair_identity']
assert sha(A/'candidate_frozen.json')==ident['calibration_candidate_sha256']
urdf=pair/'current_assembly_effective78.urdf'
assert sha(urdf)==ident['model_sha256']
eye=pair/'current_assembly_effective78_eye_on_hand.yaml'
assert sha(eye)==ident['handeye_sha256']
fk=SerialUrdfFk(urdf.read_text(),['Joint%d'%i for i in range(1,7)])
X=np.array(cand['X_tool_camera_link'])
windows={'initial':(1795504134000000000,1795504142000000000),'reached':(1795504207710000000,1795504223870000000)}
feedback={key:[] for key in windows}
with rosbag.Bag(str(G/'keyframes.bag')) as bag:
    for _,msg,_ in bag.read_messages(topics=['/alicia_d/accepted_joint_states']):
        ts=msg.header.stamp.to_nsec()
        for name,(t0,t1) in windows.items():
            if t0<=ts<=t1:
                q=np.array([msg.position[msg.name.index(n)] for n in fk.names])
                feedback[name].append((ts,q))
a={}
poses={}
for name,rows in feedback.items():
    values=np.array([q for _,q in rows])
    q=np.median(values,axis=0)
    a[name]=dict(samples=len(rows),stamp_range=[rows[0][0],rows[-1][0]],peak_to_peak_deg=np.degrees(np.ptp(values,axis=0)).tolist(),q_deg=np.degrees(q).tolist())
    poses[name]=fk(q)@X
diff=poses['initial'][:3,:3].T@poses['reached'][:3,:3]
nQ=np.array([a['initial']['q_deg'],a['reached']['q_deg']]);dq=nQ[1]-nQ[0]
D=np.linalg.norm(dq)
def angle(T,U):return float(np.degrees(np.linalg.norm(Rotation.from_dcm(T[:3,:3].T@U[:3,:3]).as_rotvec())))
def near(rows):
    result={}
    vals=np.array([r['q_deg'] for r in rows])
    for i,name in enumerate(a):
        dx=vals-nQ[i]
        L=np.linalg.norm(dx,axis=1);I=np.abs(dx).max(axis=1)
        result[name]={}
        for metric,ix in [('min_l2',np.argmin(L)),('min_linf',np.argmin(I))]:
            rr=rows[ix]
            r=fk(np.radians(rr['q_deg']))@X
            result[name][metric]=dict(row=rr,delta_sample_minus_actual_deg=dx[ix].tolist(),l2_deg=float(L[ix]),linf_deg=float(I[ix]),
              model_camera_origin_distance_mm=float(np.linalg.norm(r[:3,3]-poses[name][:3,3])*1000),model_camera_rotation_diff_deg=angle(r,poses[name]))
    proj=(vals-nQ[0])@dq/(D**2)
    return dict(count=len(rows),nearest=result,axis_min_deg=vals.min(0).tolist(),axis_max_deg=vals.max(0).tolist(),
        projected_grasp_direction_fraction_range=[float(proj.min()),float(proj.max())])
evaluation=load(A/'evaluation_final.json')
listed=[dict(station=r['station'],cohort=r['cohort'],q_deg=r['q_deg'],source_stamp_ns=r['stamp_ns'],score=r['scores']['paired_effective78']) for r in evaluation['rows']]
groups={'selected_board_all':near(listed),'training':near([r for r in listed if r['cohort']=='training']),
        'heldout_and_return':near([r for r in listed if r['cohort']!='training'])}
older=[]
seen=set()
for pattern in ['gen36_*', 'gen5_*','fixed_board*','handeye*']:
    for f in M.glob(pattern+'/*_geometry.json'):
        try:
            d=load(f)
            ns=d['source_stamp_ns'];q=np.asarray(d['accepted_positions_rad'])[:6]
            b=np.asarray(d['T_camera_board'])
            if ns in seen or q.shape!=(6,) or b.shape!=(4,4):continue
            if ns>=1795486400000000000:continue
            if not np.all(np.isfinite(q)) or not np.all(np.isfinite(b)):continue
            seen.add(ns)
            older.append(dict(station=f.parent.name,source_path=str(f),source_stamp_ns=ns,q_deg=np.degrees(q).tolist()))
        except (KeyError,ValueError,TypeError):continue
for f in (M/'gen36_handeye_refit_crosscheck_20261121_a01/inputs').glob('station*.json'):
    d=load(f)
    for r in d['rows']:
        q=np.asarray(r.get('accepted_before_q_rad',[])); after=np.asarray(r.get('accepted_after_q_rad',[]))
        if not r.get('qualified_rgb') or not np.array_equal(q,after):continue
        if q.shape!=(6,):continue
        ns=r.get('stamp_ns',r.get('source_stamp_ns'))
        if ns is None or ns in seen:continue
        seen.add(ns);older.append(dict(station=f.stem,source_path=str(f),source_stamp_ns=ns,q_deg=np.degrees(q).tolist()))
for f in (M.parent/'ros_log').glob('*/fixed_board_passive*/station_frames.json'):
    records=load(f)
    for r in records:
        ns=r['stamp_ns']; q=np.asarray(r['q_rad'])
        if ns in seen or ns>=1795486400000000000 or q.shape!=(6,) or 'T_camera_board' not in r:continue
        seen.add(ns)
        older.append(dict(station=f.parent.name,source_path=str(f),source_stamp_ns=ns,q_deg=np.degrees(q).tolist()))
groups['older_board_geometry_json_scanned']=near(older) if older else None
report=dict(current_grasp=str(G),calibration_archive=str(A),fingerprints=ident,fk_model_independent=False,
    grasp_measured=a,grasp_delta_deg=dq.tolist(),grasp_jointspace_l2_deg=float(D),grasp_model_camera_translation_mm=float(np.linalg.norm(poses['initial'][:3,3]-poses['reached'][:3,3])*1000),
    grasp_model_camera_rotation_deg=angle(poses['initial'],poses['reached']),cohorts=dict(Counter(r['cohort'] for r in listed)),
    groups=groups,sv_final=cand['sv_final'],condition_in_frozen_mm_deg_units=cand['sv_final'][0]/cand['sv_final'][-1],calibration_transforms_hash_checked=True,
    absence_scope='Current registered calibration plus earlier matching small geometry JSONs in nominated archive directories. No inference of board placement between days. No all-media exhaustive claim.')
(P/'coverage.json').write_text(json.dumps(report,indent=2))
print('actual', a, 'delta', dq, 'camera',report['grasp_model_camera_translation_mm'],report['grasp_model_camera_rotation_deg'])
for k,v in groups.items():
 if not v:continue
 print(k,v['count'],v['projected_grasp_direction_fraction_range'], np.round(v['axis_min_deg'],1),np.round(v['axis_max_deg'],1))
 for n,r in v['nearest'].items():
  rr=r['min_linf']
  print(n,rr['row']['station'],np.round(rr['delta_sample_minus_actual_deg'],1),'camera',rr['model_camera_origin_distance_mm'],rr['model_camera_rotation_diff_deg'],'score',rr['row'].get('score'))
