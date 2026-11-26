"""Frozen-X evaluation only. No fit, device calls, ROS connections or writes to sources."""
import argparse,hashlib,importlib.util,json,os,sys,time
from pathlib import Path
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
ROOT=Path('/home/zhuyupei/alicia_wa_full')
F=ROOT/'.runtime/handeye_diagnostic_current_mount_20261124_a02'
P=Path(__file__).resolve().parent
M=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
PREFIX='handeye_wide_second_axis_20261124T034158984202Z'
EXPECTED='e690a00a7daee36efd057818c419e8a749a435687ea0a8c02dd73f876ee762dd'
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def read(p):return json.loads(Path(p).read_text())
def save(p,v):
    with Path(p).open('x') as f:json.dump(v,f,indent=2,ensure_ascii=False,allow_nan=False)
def require(v,s):
    if not v:raise ValueError(s)
def module(p,name):
    spec=importlib.util.spec_from_file_location(name,p);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m
def setup():
    require(sha(F/'result/candidate_frozen.json')==EXPECTED,'frozen candidate changed')
    inputs=read(F/'approved_inputs.json');candidate=read(F/'result/candidate_frozen.json');require(sha(F/'approved_inputs.json')==candidate['input_manifest_sha256'],'old inputs changed')
    oldplan=read(F/'FROZEN_PLAN.json');require(sha(F/'FROZEN_PLAN.json')==candidate['plan_sha256'],'old fit plan changed')
    for p,h in oldplan['formal_source_bindings'].items():require(sha(p)==h,'math/model source changed')
    b=module(F/'frozen_math_helpers.py','external_frozen_helpers');b.cv2.setNumThreads(1);metric=b.load_module(b.METRIC,'external_metric');X0,_=metric.handeye(b.EYE);Xnew=b.np.asarray(candidate['X_tool_camera_link']);fk=metric.MetricFk(b.URDF.read_text());observations=read(F/'result/canonical_observations.json');train=[o for o in observations if o['group']=='board_20261124' and o['role']=='training'];require(len(train)==13,'training reference cohort changed')
    refs={}
    for name,X in [('deployed',X0),('frozen_new',Xnew)]:
        tt=[fk(b.np.asarray(o['q_rad']))@X@b.np.asarray(o['T_camera_board']) for o in train];ref=b.np.eye(4);ref[:3,3]=b.np.mean([t[:3,3] for t in tt],axis=0);ref[:3,:3]=metric.matrix(metric.rotation_mean(metric.from_matrix(b.np.asarray([t[:3,:3] for t in tt]))));refs[name]=dict(X_tool_camera_link=X.tolist(),training_reference_T_base_board=ref.tolist())
    anchor=next(o for o in observations if o['station']=='fixed_board_passive_20261124T025351461986Z');model_hashes={r['quality']['camera_model_fingerprint'] for r in inputs['records'] if r['group']=='board_20261124'};require(len(model_hashes)==1,'training camera generations differ')
    frozen=P/'EVALUATION_PLAN.json'
    plan=dict(scope='All completed stations of this new post-fit batch are external holdout. No role changes/no fit/no deployment.',candidate_sha256=EXPECTED,input_sha256=sha(F/'approved_inputs.json'),canonical_observations_sha256=sha(F/'result/canonical_observations.json'),references=refs,training_stations=[o['station'] for o in train],anchor_station=anchor['station'],anchor_stamp_ns=anchor['stamp_ns'],anchor_C=anchor['T_camera_board'],anchor_q=anchor['q_rad'],camera_model_fingerprint=next(iter(model_hashes)),pixel_convention='same canonical (p+0.5)/3-0.5, single camera_link transform',source_batch=str(M/PREFIX),source_batch_plan_sha256=sha(M/PREFIX/'FROZEN_PLAN.json'),created_time_ns=time.time_ns(),script_sha256=sha(__file__),fit_calls=0,device_commands=0)
    if not frozen.exists():save(frozen,plan)
    else:
        saved=read(frozen)
        for key in ('candidate_sha256','input_sha256','canonical_observations_sha256','references','training_stations','anchor_station','anchor_stamp_ns','anchor_C','anchor_q','camera_model_fingerprint','source_batch','source_batch_plan_sha256','script_sha256'):require(saved[key]==plan[key],'evaluation frozen binding changed '+key)
    return b,metric,fk,refs,anchor,next(iter(model_hashes))
def evaluate_station(d,b,metric,fk,refs,anchor,fingerprint):
    np=b.np;t=read(d/'terminal.json');require(t['status']=='completed' and t['commands_published']==1 and t['archive_writer']['archive_complete'],'not completed sealed station')
    gs=list(d.glob('*post_hold_geometry.json'));require(len(gs)==1,'post_hold geometry missing/ambiguous');g=read(gs[0]);stamp=g['source_stamp_ns'];require(g['quality']['camera_model_fingerprint']==fingerprint,'camera generation mismatch')
    require(sha(d/'robot_description.urdf')==sha(b.URDF),'URDF mismatch')
    q=np.asarray(g['accepted_positions_rad'][:6]);require(np.max(abs(fk(q)-np.asarray(g['T_base_tool'])))<1e-8,'FK domain mismatch');require(np.max(abs(np.asarray(g['T_tool_camera'])-np.asarray(refs['deployed']['X_tool_camera_link'])))<1e-8,'deployed X changed')
    events=[json.loads(l) for l in (d/'events.jsonl').read_text().splitlines()];settled=[e for e in events if e['event']=='settled'];post=[e for e in events if e['event']=='post_hold_observation'];require(len(settled)==len(post)==1,'station events ambiguous');require(post[0]['source_stamp_ns']==stamp and stamp>=settled[0]['stationary']['stationary_window_end_ns'],'post_hold timestamp mismatch');require(np.max(np.degrees(settled[0]['stationary']['joint_peak_to_peak_rad']))<=.15,'stationary predicate rejected')
    image=[];joints=[]
    with b.rosbag.Bag(str(d/'evidence.bag')) as bag:
        for topic,msg,_ in bag.read_messages(topics=['/bounded_response/snapshot_rgb','/alicia_d/accepted_joint_states']):
            ns=msg.header.stamp.to_nsec()
            if topic=='/bounded_response/snapshot_rgb' and ns==stamp:image.append(msg)
            elif topic=='/alicia_d/accepted_joint_states' and ns==g['accepted_stamp_ns']:
                values=dict(zip(msg.name,msg.position));joints.append(np.asarray([values['Joint%d'%j] for j in range(1,7)]))
    require(len(image)==len(joints)==1,'raw RGB or feedback identity missing/duplicate');require(np.max(abs(joints[0]-q))<1e-12 and abs(g['accepted_stamp_ns']-stamp)<=150000000,'feedback values/synchronization mismatch');msg=image[0];require(msg.encoding in ('bgr8','rgb8'),'unexpected RGB encoding');im=np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.step)[:,:msg.width*3].reshape(msg.height,msg.width,3).copy()
    if msg.encoding=='rgb8':im=im[:,:,::-1].copy()
    e=b.pure_tracker();model=e['RuntimeColorModel'](e['runtime_color_model_evidence'](g['camera_parameters'],'camera_link','/supervisor/camera/color/image_raw'),sdk=b.sdk);require(model.fingerprint==fingerprint,'canonical model mismatch')
    detector=e['CharucoTracker'].__new__(e['CharucoTracker']);detector.detection_scale=3.;detector.detection_roi=None;detector.detection_roi_padding_px=45.;detector.dictionary=b.cv2.aruco.getPredefinedDictionary(b.cv2.aruco.DICT_5X5_100);detector.board=b.cv2.aruco.CharucoBoard((12,9),.015,.01125,detector.dictionary);detector.board.setLegacyPattern(True)
    cc,ids=detector.detect_charuco_board(im);require(ids is not None and len(ids)>=35 and detector.last_edge_clearance_px>=20,'canonical image quality rejected');model.validate_rgb_detection_region(detector.last_marker_corners,cc,45.);rv,tv,rms=model.solve(detector.board.getChessboardCorners()[ids.ravel()],cc);require(rms<=1.5,'canonical reprojection rejected');C=np.eye(4);C[:3,:3]=b.cv2.Rodrigues(rv)[0];C[:3,3]=tv.ravel();C=b.OPT@C
    scores={}
    for name,v in refs.items():
        T=fk(q)@np.asarray(v['X_tool_camera_link'])@C;ref=np.asarray(v['training_reference_T_base_board']);normal=((T@b.GRID.T-ref@b.GRID.T)[:3].T@ref[:3,2])*1000
        scores[name]=dict(origin_mm=float(np.linalg.norm(T[:3,3]-ref[:3,3])*1000),center_mm=float(np.linalg.norm((T@b.CENTER-ref@b.CENTER)[:3])*1000),nine_signed_normal_mm=normal.tolist(),nine_max_abs_normal_mm=float(np.max(abs(normal))),rotation_deg=float(np.linalg.norm(metric.from_matrix(ref[:3,:3].T@T[:3,:3]).as_rotvec())*180/np.pi),T_base_board=T.tolist())
    Ca=np.asarray(anchor['T_camera_board']);Qa=np.asarray(anchor['q_rad']);actual_rgb_angle=float(np.linalg.norm(metric.from_matrix(Ca[:3,:3].T@C[:3,:3]).as_rotvec())*180/np.pi);fk_angle=float(np.linalg.norm(metric.from_matrix(fk(Qa)[:3,:3].T@fk(q)[:3,:3]).as_rotvec())*180/np.pi)
    return dict(station=d.name,source=str(d),role='external_postfreeze_whole_station',stamp_ns=stamp,accepted_stamp_ns=g['accepted_stamp_ns'],q_rad=q.tolist(),q_deg=np.degrees(q).tolist(),T_camera_board=C.tolist(),camera_model_fingerprint=fingerprint,rgb_payload_sha256=hashlib.sha256(bytes(msg.data)).hexdigest(),corners=len(ids),rms_px=rms,edge_px=detector.last_edge_clearance_px,corner_ids=ids.ravel().tolist(),source_uv=cc.reshape(-1,2).tolist(),scores=scores,rgb_board_pose_relative_rotation_from_anchor_deg=actual_rgb_angle,joint_fk_relative_rotation_from_anchor_deg=fk_angle,rotation_interpretation='RGB PnP is image-derived actual observation; FK is model prediction from measured joints. Neither is independent encoder-free angular ground truth.',sources={str(p):sha(p) for p in [d/'terminal.json',d/'events.jsonl',gs[0],d/'robot_description.urdf']},fit_calls=0)
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--last',type=int,required=True);parser.add_argument('--snapshot',required=True);a=parser.parse_args();b,metric,fk,refs,anchor,fingerprint=setup();results=[]
    for step in range(1,a.last+1):
        paths=list(M.glob(PREFIX+'_s%02d_j*'%step));require(len(paths)==1,'station path ambiguous');d=paths[0];dest=P/('station_%02d.json'%step)
        if (P/('station_%02d_FAILED.json'%step)).exists():raise RuntimeError('previous station mismatch retained; no retry')
        if dest.exists():
            row=read(dest)
            for p,h in row['sources'].items():require(sha(p)==h,'cached original changed')
        else:
            try:row=evaluate_station(d,b,metric,fk,refs,anchor,fingerprint)
            except Exception as exc:
                save(P/('station_%02d_FAILED.json'%step),dict(station=str(d),error_type=type(exc).__name__,error=str(exc),fit_calls=0));raise
            save(dest,row)
        results.append(row);print('EVALUATED',step,'RGB_rotation',row['rgb_board_pose_relative_rotation_from_anchor_deg'],'scores',row['scores'],flush=True)
    np=b.np
    def stats(v):return dict(n=len(v),rms=float(np.sqrt(np.mean(np.square(v)))),p50=float(np.median(v)),p95=float(np.percentile(v,95)),max=float(max(v)))
    summary={name:{key:stats([r['scores'][name][key] for r in results]) for key in ('origin_mm','center_mm','nine_max_abs_normal_mm','rotation_deg')} for name in refs}
    # Full pairwise raw-observation rotation span also includes the fixed baseline.
    CC=[np.asarray(anchor['T_camera_board'])]+[np.asarray(r['T_camera_board']) for r in results];angles=[]
    for i in range(len(CC)):
        for j in range(i):angles.append(float(np.linalg.norm(metric.from_matrix(CC[j][:3,:3].T@CC[i][:3,:3]).as_rotvec())*180/np.pi))
    save(P/a.snapshot,dict(evaluated_steps=a.last,summary=summary,max_rgb_board_observed_relative_rotation_deg=max(angles),max_joint_fk_rotation_from_anchor_deg=max(r['joint_fk_relative_rotation_from_anchor_deg'] for r in results),station_files=[str(P/('station_%02d.json'%i)) for i in range(1,a.last+1)],candidate_sha256=EXPECTED,fit_calls=0,acceptance_eligible=False,batch_final=False))
if __name__=='__main__':main()
