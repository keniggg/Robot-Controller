"""Canonical source-pixel board poses from sealed stationary RGB images.

One fixed detector scale, corrected pixel centers, original camera and quality
requirements. This is retrospective image analysis, never a rewrite of online
success/failure or an additional physical observation.
"""
import argparse,hashlib,importlib.util,json,time
from pathlib import Path
import cv2,numpy as np,rosbag

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--start',type=int,required=True);p.add_argument('--end',type=int,required=True)
p.add_argument('--output',type=Path,required=True);a=p.parse_args()
BASE=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
SRC=Path(__file__).with_name('charuco_tracker_pixel_center_candidate.py')
assert hashlib.sha256(SRC.read_bytes()).hexdigest()=='7dead6e6c9540de7f21c5d87f009e4c1a0a3a94734a50061c0e881ddfd31f083'
spec=importlib.util.spec_from_file_location('canonical_board_detector',SRC);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
cv2.setNumThreads(1)
a.output.mkdir()
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda:f.read(2**20),b''):h.update(b)
    return h.hexdigest()
plan=dict(scope=__doc__,start=a.start,end=a.end,detector_sha256=sha(SRC),extractor_sha256=sha(Path(__file__)),
          scale=3.,thresholds=dict(corners=35,edge_px=20,rms_px=1.5,minimum_frames=8,joint_span_deg=.15),
          sample_window='Original settled event accepted end through original post-hold source stamp, all raw paired RGB in range, no posthoc subwindow selection',
          algorithm='First image of each sealed stationary window uses full source image, then original cached ROI logic; source camera model unchanged',
          physical_commands=0,online_failures_unchanged=True)
(a.output/'plan.json').write_text(json.dumps(plan,indent=2))
index=[]
for i in range(a.start,a.end+1):
    root=BASE/('gen36_wide_board_20261121_c%02d'%i)
    terminal=json.loads((root/'terminal.json').read_text())
    if terminal['status']!='completed' or terminal['commands_published']!=1 or not terminal['archive_writer']['archive_complete']:
        raise RuntimeError('Not a completed one-step physical observation: '+str(root))
    events=[json.loads(l) for l in (root/'events.jsonl').read_text().splitlines()]
    s=next(r for r in events if r['event']=='settled');post=next(r for r in events if r['event']=='post_hold_observation')
    lo=s['stationary']['stationary_window_end_ns'];hi=post['source_stamp_ns']
    gp=next(root.glob('*_post_hold_geometry.json'));g=json.loads(gp.read_text())
    model=m.RuntimeColorModel(m.runtime_color_model_evidence(g['camera_parameters'],'camera_link','/supervisor/camera/color/image_raw'))
    assert model.fingerprint==g['quality']['camera_model_fingerprint']
    q=[];images={};depth=set();quality={};epochs=set()
    topics=['/alicia_d/accepted_joint_states','/bounded_wrist/paired_rgb',
            '/supervisor/camera/depth/image_raw','/charuco/quality','/alicia_d/control_reference_epoch']
    with rosbag.Bag(str(root/'evidence.bag')) as bag:
        for topic,msg,_ in bag.read_messages(topics=topics):
            if topic=='/alicia_d/accepted_joint_states':
                values=dict(zip(msg.name,msg.position));q.append((msg.header.stamp.to_nsec(),[values['Joint%d'%j] for j in range(1,7)]))
            elif topic=='/alicia_d/control_reference_epoch':epochs.add(msg.stamp.to_nsec())
            elif topic=='/charuco/quality':
                r=json.loads(msg.data);quality[r['source_stamp_ns']]=r
            elif topic=='/supervisor/camera/depth/image_raw':depth.add(msg.header.stamp.to_nsec())
            else:
                ns=msg.header.stamp.to_nsec()
                if lo<=ns<=hi:
                    assert ns not in images
                    im=np.frombuffer(msg.data,dtype=np.uint8).reshape(msg.height,msg.step)[:,:msg.width*3].reshape(msg.height,msg.width,3).copy()
                    if msg.encoding=='rgb8':im=im[:,:,::-1].copy()
                    images[ns]=im
    assert epochs=={s['stationary']['epoch_ns']}
    q.sort();qt=np.array([x[0] for x in q],np.int64);qs=np.array([x[1] for x in q])
    detector=m.CharucoTracker.__new__(m.CharucoTracker);detector.detection_scale=3.;detector.detection_roi=None;detector.detection_roi_padding_px=45.
    detector.dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
    detector.board=cv2.aruco.CharucoBoard((12,9),.015,.01125,detector.dictionary);detector.board.setLegacyPattern(True)
    rows=[];rejected=[]
    for ns,im in sorted(images.items()):
        try:
            assert ns in depth and ns in quality
            assert quality[ns]['camera_model_fingerprint']==model.fingerprint
            j=int(np.searchsorted(qt,ns));assert 0<j<len(qt)
            assert max(ns-int(qt[j-1]),int(qt[j])-ns)<=150_000_000
            assert np.max(abs(qs[j]-qs[j-1]))<=np.radians(.15)
            cc,ids=detector.detect_charuco_board(im)
            assert ids is not None and len(ids)>=35 and detector.last_edge_clearance_px>=20
            model.validate_rgb_detection_region(detector.last_marker_corners,cc,45.)
            obj=detector.board.getChessboardCorners()[ids.ravel()]
            rv,tv,rms=model.solve(obj,cc);assert 0<=rms<=1.5
            Copt=np.eye(4);Copt[:3,:3]=cv2.Rodrigues(rv)[0];Copt[:3,3]=tv.ravel()
            optical=np.eye(4);optical[:3,:3]=[[0,0,1],[-1,0,0],[0,-1,0]]
            C=optical@Copt
            rows.append(dict(stamp_ns=ns,q_rad=((qs[j-1]+qs[j])/2).tolist(),T_camera_board=C.tolist(),rms_px=rms,
                             corner_ids=ids.ravel().tolist(),observed_corners_uv=cc.reshape(-1,2).tolist(),
                             before_joint_ns=int(qt[j-1]),after_joint_ns=int(qt[j]),
                             online_corners=quality[ns].get('charuco_count'),online_scale=quality[ns].get('detection_scale')))
        except (AssertionError,ValueError) as exc:rejected.append(dict(stamp_ns=ns,error=str(exc) or 'original synchronized/quality predicate not met'))
    record=dict(index=i,source=str(root),original_terminal=terminal,frame_window_ns=[lo,hi],epoch_ns=s['stationary']['epoch_ns'],
                rows=rows,frames=len(rows),raw_frame_count=len(images),rejected=rejected,source_pixel_mapping='(scaled+0.5)/scale-0.5+crop_offset',
                camera_model_fingerprint=model.fingerprint,T_tool_camera=g['T_tool_camera'],detector_sha256=sha(SRC),
                sources={str(x):sha(x) for x in [root/'evidence.bag',root/'terminal.json',root/'events.jsonl',gp,root/'robot_description.urdf']})
    if len(rows)<8:
        record['status']='INSUFFICIENT_QUALIFIED_FRAMES'
    else:
        qq=np.array([r['q_rad'] for r in rows]);TT=np.array([r['T_camera_board'] for r in rows])
        C=np.eye(4);u,_,vt=np.linalg.svd(TT[:,:3,:3].mean(axis=0));C[:3,:3]=u@np.diag([1,1,np.linalg.det(u@vt)])@vt;C[:3,3]=np.median(TT[:,:3,3],axis=0)
        record.update(status='qualified' if np.max(np.ptp(qq,axis=0))<=np.radians(.15) else 'NONSTATIONARY',q_rad=np.median(qq,axis=0).tolist(),T_camera_board=C.tolist(),joint_span_deg=np.degrees(np.ptp(qq,axis=0)).tolist())
    path=a.output/('station_c%02d.json'%i)
    with path.open('x') as f:json.dump(record,f,indent=2,allow_nan=False)
    index.append(dict(index=i,status=record['status'],path=str(path),sha256=sha(path),frames=len(rows)))
    print(index[-1],flush=True)
    if record['status']!='qualified':break
with (a.output/'index.json').open('x') as f:json.dump(index,f,indent=2)
if len(index)!=a.end-a.start+1 or any(r['status']!='qualified' for r in index):raise RuntimeError('Canonical evidence incomplete; see per-station original predicates')
