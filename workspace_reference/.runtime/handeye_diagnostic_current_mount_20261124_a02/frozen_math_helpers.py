"""One frozen, offline, handeye-only fit; no ROS init or device calls."""
import ast, hashlib, importlib.util, json, sys, time
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace

def no_network(event, args):
    if event in ('socket.connect', 'socket.bind', 'socket.sendto'):
        raise RuntimeError('OFFLINE_NETWORK_FORBIDDEN: '+event)
sys.addaudithook(no_network)
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
import scipy
# The archived detector needs existing OpenCV 4.13; bind system NumPy/SciPy
# first to avoid NumPy 1.24 / SciPy 1.3.3 mixing. No installation or monkeypatch.
sys.path.insert(0,'/home/zhuyupei/.local/lib/python3.8/site-packages')
import cv2
sys.path.pop(0)
import pyrealsense2 as sdk
import rosbag

ROOT=Path('/home/zhuyupei/alicia_wa_full')
W=ROOT/'.worktrees/protocol-v3-upgrade'
M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
S=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_gen36_parameter_review_restart_20261123t030010160356z')
OUT=Path(__file__).resolve().parent
TRACKER=ROOT/'.runtime/gen36_visual_pose_audit_20261121/charuco_tracker_pixel_center_candidate.py'
METRIC=W/'.runtime/audit_joint_metric_identifiability.py'
OLD=M/'gen5_camera_arm_parameters_review_20261122_a01/handeye/results.json'
URDF=W/'.runtime/candidate_models/expanded_metric_20260929/alicia_expanded_metric_candidate.urdf'
EYE=URDF.with_name('d405_expanded_metric_candidate_eye_on_hand.yaml')
OPT=np.eye(4);OPT[:3,:3]=[[0,0,1],[-1,0,0],[0,-1,0]]
CENTER=np.array([.09,.0675,0.,1.])
GRID=np.array([[x,y,0.,1.] for x in (0.,.09,.18) for y in (0.,.0675,.135)])

def sha(p):
    h=hashlib.sha256()
    with Path(p).open('rb') as f:
        for b in iter(lambda:f.read(2**20),b''):h.update(b)
    return h.hexdigest()
def save(name,x):
    with (OUT/name).open('x') as f:json.dump(x,f,indent=2,ensure_ascii=False,allow_nan=False)
def require(x,s):
    if not x:raise ValueError(s)
def load_module(path,name):
    spec=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m
def stats(a):
    a=np.asarray(a,float)
    return dict(n=int(a.size),p50=float(np.median(a)),p95=float(np.percentile(a,95)),max=float(a.max()),rms=float(np.sqrt(np.mean(a*a))))

def pure_tracker():
    tree=ast.parse(TRACKER.read_text());nodes=[]
    fs={'prepare_detection_image','rescale_corners_to_source','marker_roi','runtime_color_model_evidence'}
    methods={'_board_points','_edge_clearance_px','_detect_markers_in_roi','detect_charuco_board'}
    for n in tree.body:
        if isinstance(n,ast.FunctionDef) and n.name in fs:nodes.append(n)
        if isinstance(n,ast.ClassDef) and n.name=='RuntimeColorModel':nodes.append(n)
        if isinstance(n,ast.ClassDef) and n.name=='CharucoTracker':
            n=deepcopy(n);n.body=[m for m in n.body if isinstance(m,ast.FunctionDef) and m.name in methods]
            require({m.name for m in n.body}==methods,'missing detector methods');nodes.append(n)
    require(len(nodes)==6,'wrong selected AST definitions')
    def fail(s):raise ValueError(s)
    e=dict(np=np,cv2=cv2,aruco=cv2.aruco,deepcopy=deepcopy,hashlib=hashlib,json=json,rospy=SimpleNamespace(logwarn=fail))
    sys.path.insert(0,str(W/'src/alicia_flexible_grasp_supervisor/src'))
    exec(compile(ast.Module(body=nodes,type_ignores=[]),str(TRACKER),'exec'),e)
    return e

def main():
    started=time.monotonic_ns();cv2.setNumThreads(1)
    require(sha(TRACKER)=='7dead6e6c9540de7f21c5d87f009e4c1a0a3a94734a50061c0e881ddfd31f083','canonical source hash mismatch')
    require(sha(URDF)=='7812d6b69e854ed9f37b4e3cbd813ecd53dab3504065b2d04d287abc6fd852e0','URDF changed')
    require(sha(EYE)=='637701accca5eb5042075c213c5e00e9b189d3cd7788d916c8c06bf89f7b1a0c','eye changed')
    require(cv2.__version__=='4.13.0' and sdk.__version__=='2.56.5','frozen imaging dependencies differ')
    metric=load_module(METRIC,'frozen_metric');X0,_=metric.handeye(EYE);fk=metric.MetricFk(URDF.read_text())
    Xold=np.asarray(json.loads(OLD.read_text())['results']['archived18_bounded']['X_tool_camera_link'])
    dirs=sorted(p for p in S.glob('fixed_board_passive_20261123T*') if '034715031285Z'<=p.name.split('T')[-1]<='073158545045Z')
    require(len(dirs)==11,'expected exactly 11 frozen passive stations')
    inputs=[];sources={str(p):sha(p) for p in (TRACKER,METRIC,OLD,URDF,EYE,Path(__file__))}
    for d in dirs:
        frames=json.loads((d/'station_frames.json').read_text());by={r['stamp_ns']:r for r in frames}
        require(len(by)==len(frames),'duplicate source stamp')
        images={}
        with rosbag.Bag(str(d/'station.bag')) as b:
            for topic,msg,_ in b.read_messages(topics=['/supervisor/camera/color/image_raw']):
                ns=msg.header.stamp.to_nsec()
                if ns in by:
                    require(ns not in images,'duplicate archived image')
                    require(msg.encoding in ('rgb8','bgr8'),'unexpected RGB encoding')
                    image=np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.step)[:,:msg.width*3].reshape(msg.height,msg.width,3).copy()
                    if msg.encoding=='rgb8':image=image[:,:,::-1].copy()
                    images[ns]=(image,hashlib.sha256(bytes(msg.data)).hexdigest(),msg.encoding)
        require(images,'no exact-stamp image')
        stamps=sorted(by);median_twice=stamps[(len(stamps)-1)//2]+stamps[len(stamps)//2]
        ns=min(images,key=lambda n:(abs(2*n-median_twice),n));r=by[ns]
        role='training' if d.name.split('T')[-1]<'060000000000Z' else 'heldout_later_block'
        if d.name.endswith('073158545045Z'):role='heldout_final_station'
        inputs.append(dict(path=d,row=r,image=images[ns][0],image_sha256=images[ns][1],encoding=images[ns][2],role=role))
        for p in (d/'station_frames.json',d/'station_summary.json',d/'station.bag',d/'camera.json',d/'camera_end.json',d/'handeye.json',d/'robot_description.urdf'):
            sources[str(p)]=sha(p)
        require(sha(d/'robot_description.urdf')==sha(URDF),'archived model mismatch')
        require(np.max(abs(fk(np.asarray(r['q_rad']))@X0-np.asarray(r['T_base_camera'])))<1e-8,'FK/X0 differs archived camera frame')
    # Pose-only de-duplication is frozen before decoding/PnP/fit outcomes.
    held=[x for x in inputs if x['role'].startswith('heldout')];kept=[]
    for x in inputs:
        if x['role']!='training':continue
        near=[y for y in held+kept if np.max(abs(np.degrees(np.asarray(x['row']['q_rad'])-y['row']['q_rad'])))<=.5]
        if near:x['role']='excluded_near_duplicate';x['duplicate_of']=near[0]['path'].name
        else:kept.append(x)
    plan=dict(scope='Offline handeye-only diagnostic; no device, ROS initialization, parameter deployment or motion',
        created_wall_time_ns=time.time_ns(),physical_steps=0,device_commands=0,
        source_hashes=sources,frame_convention='T_camera_board uses camera_link; T_camera_link_optical fixed OPT; no optical transform duplication',
        pixel_mapping='(scaled+0.5)/scale-0.5+crop_offset',detector_scale=3.,detector_first_image_roi=None,
        board=dict(squares=[12,9],square_m=.015,marker_m=.01125,legacy_pattern=True,dictionary='DICT_5X5_100'),
        selection='One archived image per whole passive station; exact integer stamp membership in accepted station_frames; closest to median accepted stamp, earlier on tie',
        grouping='Same unmoved board; train stations before 06:00 UTC, entire later block held out; final 07:31:58 station explicitly reserved; no framewise random split',
        deduplication='Training only removed if six-joint max absolute delta <= 0.5 deg against any heldout or earlier kept training station; heldout all reported, never weighted into fit',
        solver=dict(parameters='X only: 3 translation mm, 3 left rotation-vector deg; q offsets fixed zero',initial='current deployed X only',bounds='unbounded',loss='linear',max_nfev=150,xtol=1e-10,ftol=1e-10,gtol=1e-10,jac='3-point',position_residual_unit_mm=1.,orientation_residual_unit_deg=.1,residual='Original centered_residual; one equal-weight observation per retained station; board origin translation centered and chordal rotation mean'),
        numeric_gate=dict(required_rank=6,relative_floor=1e-7,absolute_floor=1e-6,max_condition=1e6,central_steps=[.001,.003]),
        metrics='Fixed training-only reference per calibration: chordal mean rotation and mean transformed board origin; center Euclidean mm, nine board points absolute signed normal displacement mm, rotation magnitude deg; train and heldout separately. No stage/pairwise mixing.',
        interpretation='No new acceptance threshold. Only diagnostic consistency and retained original requirements. Failed quality/rank stops; no alternate frames or refit. Heldout result cannot be used to change candidate. Limited J3 coverage cannot establish fault-pose accuracy.',
        samples=[dict(station=x['path'].name,role=x['role'],stamp_ns=x['row']['stamp_ns'],q_rad=x['row']['q_rad'],rgb_payload_sha256=x['image_sha256'],encoding=x['encoding'],duplicate_of=x.get('duplicate_of')) for x in inputs],
        dependencies=dict(python=sys.version,opencv=cv2.__version__,opencv_path=cv2.__file__,numpy=np.__version__,scipy=scipy.__version__,sdk=sdk.__version__,sdk_path=sdk.__file__))
    save('FROZEN_PLAN.json',plan);print('FROZEN',[(r['station'],r['role']) for r in plan['samples']],flush=True)
    e=pure_tracker();observations=[]
    for x in inputs:
        d=x['path'];r=x['row'];params=json.loads((d/'camera.json').read_text())
        model=e['RuntimeColorModel'](e['runtime_color_model_evidence'](params,'camera_link','/supervisor/camera/color/image_raw'),sdk=sdk)
        require(model.fingerprint==r['quality']['camera_model_fingerprint'],'camera fingerprint mismatch')
        t=e['CharucoTracker'].__new__(e['CharucoTracker']);t.detection_scale=3.;t.detection_roi=None;t.detection_roi_padding_px=45.
        t.dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100)
        t.board=cv2.aruco.CharucoBoard((12,9),.015,.01125,t.dictionary);t.board.setLegacyPattern(True)
        cc,ids=t.detect_charuco_board(x['image']);require(ids is not None and len(ids)>=35,'corner quality failure '+d.name)
        require(t.last_edge_clearance_px>=20.,'edge quality failure '+d.name)
        model.validate_rgb_detection_region(t.last_marker_corners,cc,45.)
        rv,tv,rms=model.solve(t.board.getChessboardCorners()[ids.ravel()],cc);require(0<=rms<=1.5,'RMS quality failure '+d.name)
        Copt=np.eye(4);Copt[:3,:3]=cv2.Rodrigues(rv)[0];Copt[:3,3]=tv.ravel();C=OPT@Copt
        o=dict(station=d.name,role=x['role'],stamp_ns=r['stamp_ns'],q_rad=r['q_rad'],bracketing_joint_stamps=r['bracketing_joint_stamps'],T_camera_board=C.tolist(),online_T_camera_board=r['T_camera_board'],corners=len(ids),rms_px=rms,edge_clearance_px=t.last_edge_clearance_px,corner_ids=ids.ravel().tolist(),source_uv=cc.reshape(-1,2).tolist(),camera_model_fingerprint=model.fingerprint,rgb_payload_sha256=x['image_sha256'])
        observations.append(o);print('CANONICAL',d.name,len(ids),rms,flush=True)
    save('canonical_observations.json',observations)
    rows=[dict(q=np.asarray(o['q_rad']),C=np.asarray(o['T_camera_board']),fk=fk,group='fixed_board_034715',role=o['role'],station=o['station']) for o in observations]
    train=[r for r in rows if r['role']=='training'];fun=lambda z:metric.centered_residual(train,X0,np.r_[z,np.zeros(4)],.1)
    def audit(z):
        result=[]
        for step in (.001,.003):
            J=metric.central_jacobian(fun,np.asarray(z),step);u,s,v=np.linalg.svd(J,full_matrices=False);th=max(s[0]*1e-7,1e-6);rank=int(np.sum(s>th));cond=float(s[0]/s[-1]) if rank==6 else None
            result.append(dict(step=step,rank=rank,singular_values=s.tolist(),condition=cond,weakest_direction=dict(zip(metric.NAMES[:6],v[-1].tolist())),local_noise_unit_sensitivity=np.sqrt(np.diag(np.linalg.pinv(J.T@J,rcond=1e-14))).tolist()))
        return result
    before=audit(np.zeros(6));save('identifiability_before_fit.json',before)
    require(all(r['rank']==6 and r['condition']<1e6 for r in before),'numeric identifiability insufficient; no fit')
    fit=least_squares(fun,np.zeros(6),jac='3-point',max_nfev=150,xtol=1e-10,ftol=1e-10,gtol=1e-10)
    z=fit.x;X=X0.copy();X[:3,3]+=z[:3]*.001;X[:3,:3]=metric.matrix(Rotation.from_rotvec(np.radians(z[3:6])))@X0[:3,:3]
    candidate=dict(X_tool_camera_link=X.tolist(),z=z.tolist(),scope='DIAGNOSTIC_CANDIDATE_NOT_ACCEPTED_OR_DEPLOYED',plan_sha256=sha(OUT/'FROZEN_PLAN.json'),observations_sha256=sha(OUT/'canonical_observations.json'),solver_success=bool(fit.success),solver_status=int(fit.status),solver_message=fit.message,nfev=int(fit.nfev),cost=float(fit.cost),optimality=float(fit.optimality),translation_shift_mm=float(np.linalg.norm(z[:3])),rotation_shift_deg=float(np.linalg.norm(z[3:6])),fit_calls=1)
    save('candidate_frozen.json',candidate)
    results={}
    for name,xx in [('deployed',X0),('archived18_bounded',Xold),('current_train_single_fit',X)]:
        T=[r['fk'](r['q'])@xx@r['C'] for r in rows];tr=[t for t,r in zip(T,rows) if r['role']=='training'];ref=np.eye(4);ref[:3,3]=np.mean([t[:3,3] for t in tr],axis=0);ref[:3,:3]=metric.matrix(metric.rotation_mean(metric.from_matrix(np.asarray([t[:3,:3] for t in tr]))));normal=ref[:3,2];values=[]
        for t,r in zip(T,rows):
            dc=(t@CENTER-ref@CENTER)[:3]*1000;ds=((t@GRID.T-ref@GRID.T)[:3].T@normal)*1000;angle=np.linalg.norm(metric.from_matrix(ref[:3,:3].T@t[:3,:3]).as_rotvec())*180/np.pi
            values.append(dict(station=r['station'],role=r['role'],origin_error_mm=float(np.linalg.norm(t[:3,3]-ref[:3,3])*1000),center_error_mm=float(np.linalg.norm(dc)),center_xyz_error_mm=dc.tolist(),nine_point_signed_normal_mm=ds.tolist(),max_abs_normal_mm=float(np.max(abs(ds))),rotation_error_deg=float(angle)))
        groups={}
        for role in ('training','heldout_later_block','heldout_final_station'):
            v=[x for x in values if x['role']==role];groups[role]=dict(stations=len(v),center_error_mm=stats([x['center_error_mm'] for x in v]),normal_abs_all_nine_points_mm=stats([abs(y) for x in v for y in x['nine_point_signed_normal_mm']]),rotation_error_deg=stats([x['rotation_error_deg'] for x in v]))
        v=[x for x in values if x['role'].startswith('heldout')];groups['heldout_all']=dict(stations=len(v),center_error_mm=stats([x['center_error_mm'] for x in v]),normal_abs_all_nine_points_mm=stats([abs(y) for x in v for y in x['nine_point_signed_normal_mm']]),rotation_error_deg=stats([x['rotation_error_deg'] for x in v]))
        for role in groups:
            vv=[x for x in values if (x['role'].startswith('heldout') if role=='heldout_all' else x['role']==role)]
            groups[role]['origin_error_mm']=stats([x['origin_error_mm'] for x in vv])
        results[name]=dict(X_tool_camera_link=xx.tolist(),training_reference_T_base_board=ref.tolist(),groups=groups,per_station=values)
    report=dict(results=results,candidate_sha256=sha(OUT/'candidate_frozen.json'),identifiability_at_solution=audit(z),completed_wall_time_ns=time.time_ns(),wall_sec=(time.monotonic_ns()-started)/1e9,physical_steps=0,device_commands=0,network_attempts=0,not_deployed=True)
    save('comparison_results.json',report)
    print('CANDIDATE',str(OUT/'candidate_frozen.json'),report['candidate_sha256'],flush=True)
    for n,v in results.items():print(n,json.dumps(v['groups']),flush=True)

if __name__=='__main__':
    try:main()
    except Exception as exc:
        save('failure.json',dict(type=type(exc).__name__,message=str(exc),physical_steps=0,device_commands=0))
        raise
