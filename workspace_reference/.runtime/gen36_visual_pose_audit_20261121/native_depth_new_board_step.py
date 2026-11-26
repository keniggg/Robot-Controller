"""Compare stationary RGB and depth-supported board measurements in a sealed step."""
import argparse
import ast
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path

import cv2
import numpy as np
import rosbag

BASE = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
WORK = Path('/home/zhuyupei/alicia_wa_full')
DEPTH_SOURCE = WORK/'.worktrees/protocol-v3-upgrade/.runtime/analyze_depth_supported_board_motion.py'
TRACKER = Path(__file__).with_name('charuco_tracker_pixel_center_candidate.py')
RGB, DEPTH, QUALITY, JOINT = '/bounded_wrist/paired_rgb', '/supervisor/camera/depth/image_raw', '/charuco/quality', '/alicia_d/accepted_joint_states'
OPT = np.eye(4)
OPT[:3, :3] = [[0,0,1],[-1,0,0],[0,-1,0]]


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024**2), b''):
            h.update(block)
    return h.hexdigest()


def load_math():
    functions = [n for n in ast.parse(DEPTH_SOURCE.read_text()).body
                 if isinstance(n, ast.FunctionDef) and n.name in ('fit_plane', 'rigid')]
    env = {'np': np}
    exec(compile(ast.Module(body=functions, type_ignores=[]), str(DEPTH_SOURCE), 'exec'), env)
    return env['fit_plane'], env['rigid']


def loader():
    assert digest(TRACKER) == '7dead6e6c9540de7f21c5d87f009e4c1a0a3a94734a50061c0e881ddfd31f083'
    spec = importlib.util.spec_from_file_location('corrected_tracker', TRACKER)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def angle(R):
    return float(np.degrees(np.linalg.norm(cv2.Rodrigues(R)[0])))


def direction(a,b):
    return float(np.degrees(np.arccos(np.clip(a@b,-1,1))))


RAY_CACHE = {}
def native_rays(params, sdk):
    from alicia_flexible_grasp.vision.rgbd_rectification import PairedPinholeRectification
    rec = params['runtime_profile']['rectification']; key=rec['depth_forward_map_sha256']
    if key not in RAY_CACHE:
        raw = rec['source_intrinsics']; mapping = PairedPinholeRectification(raw,sdk)
        assert mapping.contract['depth_forward_map_sha256'] == key
        assert mapping.contract['output_intrinsics'] == rec['output_intrinsics']
        intr=sdk.intrinsics()
        intr.width, intr.height = raw['width'],raw['height']
        intr.fx,intr.fy,intr.ppx,intr.ppy=raw['fx'],raw['fy'],raw['cx'],raw['cy']
        intr.model=getattr(sdk.distortion,raw['model']);intr.coeffs=raw['coeffs']
        uv = np.stack(np.meshgrid(np.arange(intr.width),np.arange(intr.height)),axis=-1).reshape(-1,2)
        unit = np.asarray([sdk.rs2_deproject_pixel_to_point(intr,p.tolist(),1.) for p in uv])
        assert np.all(unit[:,2]==1)
        table = np.full((mapping.height*mapping.width,3),np.nan)
        table[mapping.target_indices]=unit[mapping.source_indices]
        RAY_CACHE[key]=table.reshape(mapping.height,mapping.width,3)
    return RAY_CACHE[key]


def estimate(rgb, z16, q, tracker, model, K, depth_scale, fitter, rigid, depth_rays):
    assert q['pose_ok'] and q['camera_model_fingerprint'] == model.fingerprint
    assert q['charuco_count'] >= 35 and q['edge_clearance_px']>=20 and q['reprojection_rms_px']<=1.5
    cc, ids = tracker.detect_charuco_board(rgb)
    assert ids is not None and len(ids)>=35 and tracker.last_edge_clearance_px >= 20
    model.validate_rgb_detection_region(tracker.last_marker_corners, cc, 45)
    obj = tracker.board.getChessboardCorners()[ids.ravel()]
    pixels = cc.reshape(-1,2)
    rv,tv,rms = model.solve(obj,pixels)
    assert rms<=1.5
    pnp=np.eye(4);pnp[:3,:3]=cv2.Rodrigues(rv)[0];pnp[:3,3]=tv.ravel()
    hull = cv2.convexHull(pixels.astype(np.float32)).reshape(-1,2)
    mask = np.zeros(z16.shape,np.uint8)
    cv2.fillConvexPoly(mask,np.rint(hull).astype(np.int32),1)
    mask = cv2.erode(mask,np.ones((9,9),np.uint8))
    y,x=np.where(mask!=0)
    use=(x%2==0)&(y%2==0)
    x,y=x[use],y[use]
    z=z16[y,x].astype(float)*depth_scale
    valid=(z>.03)&(z<1.)
    x,y,z=x[valid],y[valid],z[valid]
    assert len(z)>=500
    xyz=depth_rays[y,x]*z[:,None]
    assert np.isfinite(xyz).all()
    train=(x//16+y//16)%2==0
    assert min(sum(train),sum(~train))>=100
    normal, offset, plane = fitter(xyz[train])
    held = np.abs(xyz[~train]@normal+offset)*1000
    rays=np.c_[model.normalized_points(pixels).reshape(-1,2),np.ones(len(pixels))]
    denom=rays@normal
    assert np.min(abs(denom))>.1
    distance=-offset/denom
    assert np.all((distance>.03)&(distance<1.))
    corner_xyz=rays*distance[:,None]
    depth_pose, depth_fit=rigid(obj,corner_xyz)
    return dict(pnp=pnp.tolist(), depth_pose=depth_pose.tolist(), ids=ids.ravel().tolist(),
                pixels=pixels.tolist(), xyz=corner_xyz.tolist(), depth_normal=normal.tolist(),
                depth_plane_inlier_fraction=plane['inlier_fraction'], depth_spatial_holdout_abs_p95_mm=float(np.percentile(held,95)),
                depth_pose_rms_mm=depth_fit['rms_mm'],rgb_rms_px=rms, depth_count=len(z), board_corners=len(ids),
                normal_gap_deg=direction(normal,pnp[:3,2]*np.sign(pnp[2,2])))


def pose_mean(poses):
    a=np.asarray(poses);T=np.eye(4)
    u,s,v=np.linalg.svd(a[:,:3,:3].mean(0));T[:3,:3]=u@np.diag([1,1,np.linalg.det(u@v)])@v
    T[:3,3]=np.median(a[:,:3,3],axis=0)
    return T


def analyze(root):
    assert root.parent==BASE
    read = lambda p:json.loads(p.read_text())
    terminal=read(root/'terminal.json')
    assert terminal['status']=='completed' and terminal['commands_published']==1 and terminal['archive_writer']['archive_complete']
    assert read(root/'archive_writer_summary.json')['archive_complete']
    baseline=root/'baseline_geometry.json';post=next(root.glob('*_post_hold_geometry.json'))
    g0,g1=read(baseline),read(post)
    assert g0['quality']['camera_model_fingerprint']==g1['quality']['camera_model_fingerprint']
    events=[json.loads(line) for line in (root/'events.jsonl').read_text().splitlines()]
    settled=next(e for e in events if e['event']=='settled')['stationary']['stationary_window_end_ns']
    command=next(e for e in events if e['event']=='command')['command_stamp_ns']
    # Last 1.2 sec ending at each frozen authoritative snapshot; untouched by outcome.
    windows=[(g0['source_stamp_ns']-1200000000,g0['source_stamp_ns']),
             (max(settled,g1['source_stamp_ns']-1200000000),g1['source_stamp_ns'])]
    assert windows[0][1]<command and windows[1][0]>=settled
    rgb,depth,quality,joints={},{},{},{}
    with rosbag.Bag(str(root/'evidence.bag'),'r') as bag:
        for topic,msg,_ in bag.read_messages(topics=[RGB,DEPTH,QUALITY,JOINT]):
            if topic==JOINT:
                assert msg.header.frame_id=='sdk_measured'
                joints[msg.header.stamp.to_nsec()]=np.array([msg.position[msg.name.index('Joint%d'%j)] for j in range(1,7)])
                continue
            if topic==QUALITY:
                d=json.loads(msg.data);ns=d['source_stamp_ns']
            else:ns=msg.header.stamp.to_nsec()
            if not any(lo<=ns<=hi for lo,hi in windows):continue
            if topic==QUALITY:quality[ns]=d;continue
            assert msg.header.frame_id=='camera_link' and not msg.is_bigendian
            b=np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.step)
            if topic==RGB:
                assert msg.encoding=='bgr8' and ns not in rgb
                rgb[ns]=b[:,:msg.width*3].reshape(msg.height,msg.width,3).copy()
            else:
                assert msg.encoding=='16UC1' and ns not in depth
                depth[ns]=b[:,:msg.width*2].copy().view(np.uint16)
    m=loader();fitter,rigid=load_math();js=sorted(joints)
    sides=[]
    for (lo,hi),g in zip(windows,[g0,g1]):
        cam=g['camera_parameters'];model=m.RuntimeColorModel(m.runtime_color_model_evidence(cam,'camera_link','/supervisor/camera/color/image_raw'))
        K=model.evidence['color_intrinsics']
        native = native_rays(cam,model.sdk)
        assert K['model']=='none' and not any(K['coeffs']) and cam['runtime_profile']['geometry_intrinsics']==K
        tracker=m.CharucoTracker.__new__(m.CharucoTracker)
        tracker.dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
        tracker.board=cv2.aruco.CharucoBoard((12,9),.015,.01125,tracker.dictionary);tracker.board.setLegacyPattern(True)
        tracker.detection_scale=3.;tracker.detection_roi=None;tracker.detection_roi_padding_px=45.
        frames=[];reject=[]
        for ns in sorted(n for n in rgb if lo<=n<=hi):
            try:
                assert ns in depth and ns in quality,'missing exact depth/quality'
                j=int(np.searchsorted(js,ns))
                assert 0<j<len(js) and max(ns-js[j-1],js[j]-ns)<150000000,'missing accepted joint bracket'
                target=np.array(g['accepted_positions_rad'][:6])
                assert all(np.max(abs(joints[t]-target))<=np.deg2rad(.15) for t in js[j-1:j+1]),'unsettled bracket'
                assert rgb[ns].shape[:2]==depth[ns].shape==(K['height'],K['width'])
                r=estimate(rgb[ns],depth[ns],quality[ns],tracker,model,K,cam['depth_scale'],fitter,rigid,native)
                r.update(stamp_ns=ns,joint_stamps=js[j-1:j+1],q_bracket=[joints[t].tolist() for t in js[j-1:j+1]])
                frames.append(r)
            except (AssertionError,ValueError) as exc:reject.append([ns,str(exc) or 'unqualified image or numerical geometry'])
        assert len(frames)>=8,(len(frames),reject)
        fk_cam=np.array(g['T_base_tool'])@np.array(g['T_tool_camera'])@OPT
        sides.append(dict(window_ns=[lo,hi],frames=frames,rejected=reject,q_rad=g['accepted_positions_rad'][:6],
                          T_base_optical=fk_cam.tolist(),pnp=pose_mean([f['pnp'] for f in frames]).tolist(),
                          depth_pose=pose_mean([f['depth_pose'] for f in frames]).tolist()))
    summary=compare(sides[0],sides[1])
    src=[root/'evidence.bag',baseline,post,root/'events.jsonl',root/'terminal.json',root/'robot_description.urdf',DEPTH_SOURCE,TRACKER,Path(__file__)]
    return dict(step=root.name, summary=summary,sides=sides,sources={str(x):digest(x) for x in src},
                plan='All pairs in 1.2 s ending at original snapshots. Signed unmodified accepted feedback bracket within 150 ms/0.15 degrees; board image gates 35 corners, 20 px margin, 1.5 px RMS. Exact original SDK source ray for every mapped Z16 cell from the hash-verified forward map, Z16 hull eroded 4px, subsample by 2, fixed 1.5mm seeded robust depth plane, disjoint checkerboard spatial validation; IDs used for in-plane pose. Physical board assumed fixed.',
                limits='Both estimators share camera intrinsics, RGB corner localization, alignment and board geometry. Within-window frames are repeated exposures and not independent motion trials.')


def compare(a,b):
    fk=np.linalg.inv(np.asarray(b['T_base_optical']))@np.asarray(a['T_base_optical'])
    rgb=np.asarray(b['pnp'])@np.linalg.inv(np.asarray(a['pnp']))
    dep=np.asarray(b['depth_pose'])@np.linalg.inv(np.asarray(a['depth_pose']))
    return dict(frames=[len(x['frames']) for x in (a,b)],accepted_delta_deg=np.rad2deg(np.asarray(b['q_rad'])-a['q_rad']).tolist(),
                fk_deg=angle(fk[:3,:3]), rgb_deg=angle(rgb[:3,:3]), depth_deg=angle(dep[:3,:3]),
                rotation_error_to_fk_deg=dict(rgb=angle(fk[:3,:3].T@rgb[:3,:3]),depth=angle(fk[:3,:3].T@dep[:3,:3])),
                rotation_rgb_to_depth_deg=angle(rgb[:3,:3].T@dep[:3,:3]),
                translation_error_to_fk_mm=dict(rgb=np.linalg.norm(fk[:3,3]-rgb[:3,3])*1000,depth=np.linalg.norm(fk[:3,3]-dep[:3,3])*1000),
                depth_spatial_holdout_p95_median_mm=[float(np.median([f['depth_spatial_holdout_abs_p95_mm'] for f in x['frames']])) for x in (a,b)],
                plane_normal_gap_median_deg=[float(np.median([f['normal_gap_deg'] for f in x['frames']])) for x in (a,b)])


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('root',type=Path);ap.add_argument('output',type=Path);args=ap.parse_args()
    assert os.environ['ROS_MASTER_URI']=='http://127.0.0.1:1'
    cv2.setNumThreads(1)
    result=analyze(args.root)
    with args.output.open('x') as f:json.dump(result,f,indent=2,allow_nan=False)
    print(json.dumps(result['summary']))
