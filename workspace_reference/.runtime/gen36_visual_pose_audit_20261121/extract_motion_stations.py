"""Offline exact-stamp fixed-board observations from completed one-axis bags.

No ROS master, devices, commands, fitting, or production writes. Correlated
images are combined into one physical pose, never counted as independent poses.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import numpy as np
import rosbag
from scipy.spatial.transform import Rotation

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--start',type=int,default=1)
p.add_argument('--end',type=int,required=True)
p.add_argument('--output',type=Path,required=True)
a=p.parse_args()
STORE=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
WT=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0,str(WT/'.runtime'))
import audit_joint_metric_identifiability as metric
def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(2**20),b''):h.update(block)
    return h.hexdigest()
def transform(msg):
    q=msg.transform.rotation;t=msg.transform.translation
    T=np.eye(4);T[:3,:3]=metric.matrix(Rotation.from_quat([q.x,q.y,q.z,q.w]));T[:3,3]=[t.x,t.y,t.z]
    return T
stations=[];sources={};rejected={}
for index in range(a.start,a.end+1):
    root=STORE/('gen36_wide_board_20261121_c%02d'%index)
    paths={k:root/k for k in ['terminal.json','events.jsonl','proposal.json','robot_description.urdf','evidence.bag']}
    terminal=json.loads(paths['terminal.json'].read_text())
    assert terminal['status']=='completed' and terminal['commands_published']==1
    assert terminal['archive_writer']['archive_complete']
    events=[json.loads(l) for l in paths['events.jsonl'].read_text().splitlines()]
    settled=next(r for r in events if r['event']=='settled')
    post=next(r for r in events if r['event']=='post_hold_observation')
    lo=settled['stationary']['stationary_window_end_ns']
    hi=post['source_stamp_ns']
    assert hi>lo
    geometry_path=next(root.glob('*_post_hold_geometry.json'))
    paths['geometry']=geometry_path;geometry=json.loads(geometry_path.read_text())
    fingerprint=geometry['quality']['camera_model_fingerprint']
    camera={};quality={};q=[];rgb=set();depth=set();epochs=set()
    topics=['/tf','/charuco/quality','/alicia_d/accepted_joint_states',
            '/bounded_wrist/paired_rgb','/supervisor/camera/depth/image_raw','/alicia_d/control_reference_epoch']
    with rosbag.Bag(str(paths['evidence.bag'])) as bag:
        for topic,msg,_ in bag.read_messages(topics=topics):
            if topic=='/tf':
                for tr in msg.transforms:
                    if tr.header.frame_id=='camera_link' and tr.child_frame_id=='charuco_board':
                        ns=tr.header.stamp.to_nsec()
                        assert ns not in camera
                        camera[ns]=transform(tr)
            elif topic=='/charuco/quality':
                r=json.loads(msg.data);ns=r['source_stamp_ns'];assert isinstance(ns,int)
                assert ns not in quality;quality[ns]=r
            elif topic=='/alicia_d/accepted_joint_states':
                by=dict(zip(msg.name,msg.position));q.append((msg.header.stamp.to_nsec(),[by['Joint%d'%i] for i in range(1,7)]))
            elif topic=='/alicia_d/control_reference_epoch':epochs.add(msg.stamp.to_nsec())
            elif topic=='/bounded_wrist/paired_rgb':rgb.add(msg.header.stamp.to_nsec())
            else:depth.add(msg.header.stamp.to_nsec())
    assert epochs=={settled['stationary']['epoch_ns']},epochs
    q.sort();qt=np.array([r[0] for r in q],dtype=np.int64);qs=np.array([r[1] for r in q])
    rows=[];bad=[]
    for ns in sorted(s for s in quality if lo<=s<=hi):
        r=quality[ns];j=int(np.searchsorted(qt,ns));reason=None
        if not(ns in camera and ns in rgb and ns in depth):reason='missing exact RGB/depth/quality/board tuple'
        elif r['camera_model_fingerprint']!=fingerprint:reason='camera fingerprint mismatch'
        elif not(r.get('pose_ok') is True and r.get('charuco_count',0)>=35 and r.get('edge_clearance_px',-1)>=20 and 0<=r.get('reprojection_rms_px',float('inf'))<=1.5):reason='original board quality gate'
        elif j==0 or j==len(qt) or max(ns-int(qt[j-1]),int(qt[j])-ns)>150_000_000:reason='joint bracket missing or stale'
        elif np.max(abs(qs[j]-qs[j-1]))>np.radians(.15):reason='nonstationary joint bracket'
        if reason:bad.append(dict(stamp_ns=ns,reason=reason));continue
        qq=(qs[j-1]+qs[j])/2
        rows.append(dict(stamp_ns=ns,q_rad=qq.tolist(),joint_before_ns=int(qt[j-1]),joint_after_ns=int(qt[j]),
                         T_camera_board=camera[ns].tolist(),corners=r['charuco_count'],rms_px=r['reprojection_rms_px']))
    assert len(rows)>=8,(root,len(rows),bad)
    qq=np.array([r['q_rad'] for r in rows]);assert np.max(np.ptp(qq,axis=0))<=np.radians(.15)
    TT=np.array([r['T_camera_board'] for r in rows]);C=np.eye(4)
    C[:3,:3]=metric.matrix(metric.rotation_mean(metric.from_matrix(TT[:,:3,:3])))
    C[:3,3]=np.median(TT[:,:3,3],axis=0)
    prop=json.loads(paths['proposal.json'].read_text());fk=metric.MetricFk(paths['robot_description.urdf'].read_text())
    assert fk.sha==prop['robot_description_sha256']
    station=dict(index=index,source=str(root),epoch_ns=settled['stationary']['epoch_ns'],joint=prop['joint'],
                 q_rad=np.median(qq,axis=0).tolist(),T_camera_board=C.tolist(),frames=len(rows),rows=rows,
                 camera_model_fingerprint=fingerprint,T_tool_camera=geometry['T_tool_camera'],
                 frame_window_ns=[lo,hi],joint_span_deg=np.degrees(np.ptp(qq,axis=0)).tolist(),
                 translation_spread_from_mean_mm=float(np.max(np.linalg.norm(TT[:,:3,3]-C[:3,3],axis=1))*1000),
                 rotation_spread_from_mean_deg=float(max(np.degrees(np.linalg.norm(metric.from_matrix(C[:3,:3].T@t[:3,:3]).as_rotvec())) for t in TT)))
    stations.append(station);rejected[str(index)]=bad
    for path in paths.values():sources[str(path)]=sha(path)
    print('station',index,'frames',len(rows),'J3_deg',round(np.degrees(station['q_rad'][2]),3),flush=True)
out=dict(method='Exact source timestamps, original quality gate, bracketed stationary joints; each completed post-settle window is one physical pose.',
         physical_commands_by_this_program=0,stations=stations,rejected=rejected,sources=sources,
         extractor_sha256=sha(Path(__file__)))
with a.output.open('x') as f:json.dump(out,f,indent=2,allow_nan=False)
