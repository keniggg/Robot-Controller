"""Offline replay of the unmodified detector at its supported scales."""
import hashlib,importlib.util,json,time
from pathlib import Path
import cv2,numpy as np,rosbag

ROOT=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
BASE=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
E=BASE/'gen36_visual_relative_pose_20261121_a01'
source=Path('/home/zhuyupei/alicia_wa_full/.runtime/gen36_visual_pose_audit_20261121/charuco_tracker_pixel_center_candidate.py')
spec=importlib.util.spec_from_file_location('offline_tracker_scale',source);module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
cv2.setNumThreads(1)
geometry=json.loads((BASE/'gen36_wide_board_20261121_c35/center_J3_post_hold_geometry.json').read_text())
model=module.RuntimeColorModel(module.runtime_color_model_evidence(geometry['camera_parameters'],'camera_link','/supervisor/camera/color/image_raw'))
frames=[]
with rosbag.Bag(str(BASE/'gen36_wide_board_20261121_c36/evidence.bag')) as bag:
    for _,msg,_ in bag.read_messages(topics=['/bounded_wrist/paired_rgb']):
        im=np.frombuffer(msg.data,dtype=np.uint8).reshape(msg.height,msg.step)[:,:msg.width*3].reshape(msg.height,msg.width,3).copy()
        if msg.encoding=='rgb8':im=im[:,:,::-1].copy()
        frames.append((msg.header.stamp.to_nsec(),im))
results={}
for scale in [1.5,3.]:
    tracker=module.CharucoTracker.__new__(module.CharucoTracker)
    tracker.detection_scale=scale;tracker.detection_roi=None;tracker.detection_roi_padding_px=45.
    tracker.dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
    tracker.board=cv2.aruco.CharucoBoard((12,9),.015,.01125,tracker.dictionary);tracker.board.setLegacyPattern(True)
    rows=[]
    for ns,im in frames:
        t=time.perf_counter();corners,ids=tracker.detect_charuco_board(im);elapsed=time.perf_counter()-t
        row=dict(stamp_ns=ns,corners=0 if ids is None else len(ids),markers=tracker.last_marker_count,
                 detector_sec=elapsed,roi=tracker.detection_roi,qualified=False)
        if ids is not None and len(ids)>=4:
            try:
                model.validate_rgb_detection_region(tracker.last_marker_corners,corners,45.)
                obj=tracker.board.getChessboardCorners()[ids.ravel()]
                rv,tv,rms=model.solve(obj,corners)
                row.update(rvec=rv.ravel().tolist(),tvec=tv.ravel().tolist(),rms_px=rms,
                           qualified=bool(len(ids)>=35 and tracker.last_edge_clearance_px>=20 and rms<=1.5))
            except ValueError as exc:row['error']=str(exc)
        rows.append(row)
    results[str(scale)]=dict(frames=len(rows),qualified=sum(r['qualified'] for r in rows),
        corners_min_p50_max=np.quantile([r['corners'] for r in rows],[0,.5,1]).tolist(),
        detection_ms_p50_p95=(1000*np.quantile([r['detector_sec'] for r in rows],[.5,.95])).tolist(),rows=rows)
    print(scale,{k:v for k,v in results[str(scale)].items() if k!='rows'},flush=True)
output=dict(scope='Same sealed c36 images through pixel-center candidate detector; no ROS init or device opening.',
    source=str(source),source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),model_fingerprint=model.fingerprint,
    unchanged_qualification='35 corners, 20 source-pixel edge, RMS <= 1.5 px, observed RGB support, source camera model',results=results,
    limitation='Supported detector input rescaling only; no runtime/source-camera resolution change. Offline timing is not fresh online qualification.')
with (E/'detector_pixel_center_replay.json').open('x') as f:json.dump(output,f,indent=2,allow_nan=False)
