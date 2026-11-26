"""Evaluate a frozen offline fit on new physical poses, without refitting."""
import json
from pathlib import Path
import sys
import numpy as np
sys.path.insert(0,'/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime')
import audit_joint_metric_identifiability as m
extracted,fitfile,output=map(Path,sys.argv[1:])
d=json.loads(extracted.read_text());fit=json.loads(fitfile.read_text())
fk=m.MetricFk(Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime/candidate_models/expanded_metric_20260929/alicia_expanded_metric_candidate.urdf').read_text())
train=[r for r in fit['train'] if r['group']==['automatic_current']]
assert train and all(r['index']>=15 for r in d['stations'])
center=np.array([.09,.0675,0,1]);report={}
for name,v in fit['results'].items():
    X=np.array(v['T_tool_camera']);off=np.array(v['joint_offset_rad'])
    predict=lambda q,C:fk(np.array(q)+off)@X@np.array(C)
    old=np.array([predict(r['q'],r['C']) for r in train]);mean=np.eye(4)
    mean[:3,:3]=m.matrix(m.rotation_mean(m.from_matrix(old[:,:3,:3])))
    mean[:3,3]=old[:,:3,3].mean(axis=0)
    rows=[]
    for r in d['stations']:
        Y=predict(r['q_rad'],r['T_camera_board'])
        delta=(Y-mean)@center
        rows.append(dict(index=r['index'],J3_deg=float(np.degrees(r['q_rad'][2])),
                         board_center_from_frozen_training_mean_mm=float(np.linalg.norm(delta[:3])*1000),
                         board_center_delta_xyz_mm=(delta[:3]*1000).tolist(),
                         orientation_from_training_mean_deg=float(np.degrees(np.linalg.norm(m.from_matrix(mean[:3,:3].T@Y[:3,:3]).as_rotvec())))))
    report[name]=dict(rows=rows,max_center_drift_mm=max(r['board_center_from_frozen_training_mean_mm'] for r in rows),
                      max_orientation_drift_deg=max(r['orientation_from_training_mean_deg'] for r in rows))
    print(name,report[name]['max_center_drift_mm'],report[name]['max_orientation_drift_deg'],flush=True)
result=dict(fit_source=str(fitfile),fit_sha256=m.hashlib.sha256(fitfile.read_bytes()).hexdigest(),
            data_source=str(extracted),data_sha256=m.hashlib.sha256(extracted.read_bytes()).hexdigest(),
            physical_poses=len(d['stations']),results=report,
            interpretation='Fixed-board repeatability against pre-fit training anchor; not externally surveyed absolute accuracy, not grasp acceptance. No refitting or deployment.')
with output.open('x') as f:json.dump(result,f,indent=2,allow_nan=False)
