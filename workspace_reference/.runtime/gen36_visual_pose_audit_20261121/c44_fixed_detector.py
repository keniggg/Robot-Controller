"""Two fixed detector scales on all 98 C44 post-settle source BGR images."""
import csv
import hashlib
import importlib.util
import json
import os
import time
from pathlib import Path

import cv2
import numpy as np
import rosbag

ROOT=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
OUT=ROOT/'gen36_offline_resume_20261121_a02'
RUN=ROOT/'gen36_wide_board_20261121_c44'
CAND=Path(__file__).with_name('charuco_tracker_pixel_center_candidate.py')
CAND_SHA='7dead6e6c9540de7f21c5d87f009e4c1a0a3a94734a50061c0e881ddfd31f083'

def sha(data):return hashlib.sha256(data).hexdigest()

def write_new(name, data):
    with (OUT/name).open('x') as f:json.dump(data,f,indent=2,ensure_ascii=False,allow_nan=False)

def run():
    assert os.environ.get('ROS_MASTER_URI')=='http://127.0.0.1:1'
    cv2.setNumThreads(1)
    cv2.ocl.setUseOpenCL(False)
    assert cv2.getNumThreads()==1 and sha(CAND.read_bytes())==CAND_SHA
    audit=json.loads((OUT/'c44_observation_audit.json').read_bytes())
    left,right=audit['frames']['settled_to_failure_tail_start']['interval_ns']
    with (OUT/'c44_observation_frames.csv').open() as f:
        chosen=sorted([r for r in csv.DictReader(f) if left<=int(r['quality_bag_ns'])<right],key=lambda r:int(r['source_ns']))
    ids=[int(r['source_ns']) for r in chosen];targets=set(ids)
    assert len(ids)==len(targets)==98 and all(r['all_recorded']=='True' for r in chosen)
    images={}
    with rosbag.Bag(str(RUN/'evidence.bag'),'r') as bag:
        for _,msg,_ in bag.read_messages(topics=['/bounded_wrist/paired_rgb']):
            ns=msg.header.stamp.to_nsec()
            if ns not in targets:continue
            assert ns not in images and msg.encoding=='bgr8' and msg.header.frame_id=='camera_link' and (msg.width,msg.height)==(653,489)
            raw=np.frombuffer(msg.data,dtype=np.uint8).reshape(msg.height,msg.step)
            images[ns]=raw[:,:3*msg.width].reshape(msg.height,msg.width,3).copy()
    assert set(images)==targets
    geometry=(RUN/'baseline_geometry.json').read_bytes();geom=json.loads(geometry)
    fp=geom['quality']['camera_model_fingerprint']
    assert all(r['matched_model']=='True' and r['board_settings']=='True' for r in chosen)
    scales=(3.,4.)
    plan=dict(candidate=str(CAND),candidate_sha256=CAND_SHA,baseline_geometry_sha256=sha(geometry),
              script_sha256=sha(Path(__file__).read_bytes()),input_csv_sha256=sha((OUT/'c44_observation_frames.csv').read_bytes()),
              bag_sha256=audit['source_sha256'][str(RUN/'evidence.bag')],source_fingerprint=fp,scales=scales,
              selection='All 98 quality receipts by bag time in [settled,tail_start) whose original exposure is bound to archived BGR; original exposure order.',
              interval_ns=[left,right],gates={'min_corners':35,'min_edge_px':20,'max_rms_px':1.5,'rgb_valid_region_with_padding_px':45},
              first_frame_roi='full_frame_each_scale',subsequent_roi='unchanged detector ROI update and full-frame fallback',
              opencv_threads=1,opencl=False,opencv=cv2.__version__,numpy=np.__version__,frames=[{'stamp_ns':t,'bgr_sha256':sha(images[t].tobytes())} for t in ids])
    write_new('c44_detector_frozen.json',plan)
    spec=importlib.util.spec_from_file_location('c44_offline_detector',CAND)
    mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
    evidence=mod.runtime_color_model_evidence(geom['camera_parameters'],'camera_link','/supervisor/camera/color/image_raw')
    model=mod.RuntimeColorModel(evidence)
    assert model.fingerprint==fp
    output={}
    for scale in scales:
        d=mod.CharucoTracker.__new__(mod.CharucoTracker)
        d.detection_scale=scale;d.detection_roi=None;d.detection_roi_padding_px=45.
        d.dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
        d.board=cv2.aruco.CharucoBoard((12,9),.015,.01125,d.dictionary);d.board.setLegacyPattern(True)
        rows=[]
        for t,online in zip(ids,chosen):
            row=dict(stamp_ns=t,online_corners=int(online['corners']),start_roi=d.detection_roi,qualified=False)
            start=time.monotonic()
            corners,corner_ids=d.detect_charuco_board(images[t])
            row['detector_wall_ms']=1000*(time.monotonic()-start)
            n=0 if corner_ids is None else len(corner_ids)
            row.update(markers=d.last_marker_count,corners=n,edge_px=d.last_edge_clearance_px,rms_px=None,rgb_valid=False,next_roi=d.detection_roi)
            if n>=4:
                try:
                    model.validate_rgb_detection_region(d.last_marker_corners,corners,45.)
                    row['rgb_valid']=True
                    obj=d.board.getChessboardCorners()[corner_ids.ravel()]
                    rv,tv,rms=model.solve(obj,corners)
                    row.update(rvec=rv.ravel().tolist(),tvec=tv.ravel().tolist(),rms_px=float(rms))
                except (ValueError,cv2.error) as exc:row['solve_error']=str(exc)
            row['failed']=[key for key,ok in [('corners',n>=35),('source_edge',row['edge_px'] is not None and row['edge_px']>=20),
                            ('source_rgb_valid',row['rgb_valid']),('pose_rms',row['rms_px'] is not None and 0<=row['rms_px']<=1.5)] if not ok]
            row['qualified']=not row['failed']
            rows.append(row)
        stats=dict(n=len(rows),qualified=sum(r['qualified'] for r in rows),missing=sorted(targets-{r['stamp_ns'] for r in rows}),
                   corners_range=[min(r['corners'] for r in rows),float(np.median([r['corners'] for r in rows])),max(r['corners'] for r in rows)],
                   agrees_online_count=sum(r['corners']==r['online_corners'] for r in rows),failed_gate_totals={k:sum(k in r['failed'] for r in rows) for k in ['corners','source_edge','source_rgb_valid','pose_rms']},
                   detector_wall_p50_p95_ms=np.percentile([r['detector_wall_ms'] for r in rows],[50,95]).tolist())
        output[str(scale)]={'summary':stats,'frames':rows};print(scale,stats,flush=True)
    write_new('c44_detector_results.json',{'scope':'Retrospective geometry and RGB quality; new detector state starts at first full image independently at each scale. No transport or exposure latency certification.', 'plan_sha256':sha((OUT/'c44_detector_frozen.json').read_bytes()),'results':output})
if __name__=='__main__':run()
