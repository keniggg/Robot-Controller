"""Additional requested baseline/axis metrics; no solver or changes to prior scores."""
import hashlib,importlib.util,json,os,sys,time,io,ast,math
from pathlib import Path
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
P=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('frozen_external_evaluator',Path('/home/zhuyupei/alicia_wa_full/.runtime/handeye_external_second_axis_20261124_a01/evaluate.py'));ev=importlib.util.module_from_spec(spec);spec.loader.exec_module(ev)
b,metric,fk,refs,old_anchor,fingerprint=ev.setup();np=b.np
d=ev.M/'handeye_j3_translation_20261124T040702390369Z_s01_j4';gp=d/'baseline_geometry.json';g=ev.read(gp);q0=np.asarray(g['accepted_positions_rad'][:6]);ns=g['source_stamp_ns']
ev.require(g['quality']['camera_model_fingerprint']==fingerprint,'baseline camera mismatch');ev.require(np.max(abs(fk(q0)-np.asarray(g['T_base_tool'])))<1e-8,'baseline FK mismatch')
s=None # Reconstructed below with the original accepted_stationary_window.

imlist=[];qlist=[];qmsg_hashes=[];accepted_all=[];epochs=[];snapshot_receipts=[];accepted_with_receipt=[]
with b.rosbag.Bag(str(d/'evidence.bag')) as bag:
    for topic,msg,bag_stamp in bag.read_messages(topics=['/bounded_response/snapshot_rgb','/alicia_d/accepted_joint_states','/alicia_d/control_reference_epoch']):
        if topic=='/alicia_d/control_reference_epoch': epochs.append(msg.stamp.to_nsec())
        if topic=='/alicia_d/accepted_joint_states' and msg.header.stamp.to_nsec()<=g['accepted_stamp_ns']: accepted_with_receipt.append((msg,bag_stamp.to_nsec()))
        if topic=='/bounded_response/snapshot_rgb' and msg.header.stamp.to_nsec()==ns:imlist.append(msg);snapshot_receipts.append(bag_stamp.to_nsec())
        elif topic=='/alicia_d/accepted_joint_states' and msg.header.stamp.to_nsec()==g['accepted_stamp_ns']:
            z=dict(zip(msg.name,msg.position));qlist.append(np.asarray([z['Joint%d'%j] for j in range(1,7)]));stream=io.BytesIO();msg.serialize(stream);qmsg_hashes.append(hashlib.sha256(stream.getvalue()).hexdigest())
ev.require(snapshot_receipts,'snapshot receipt missing');snapshot_ns=min(snapshot_receipts);accepted_all=[m for m,t in accepted_with_receipt if t<=snapshot_ns]
original=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/stationary_following.py')
selected=[n for n in ast.parse(original.read_text()).body if isinstance(n,ast.FunctionDef) and n.name in ('_window','accepted_stationary_window')]
ev.require(len(selected)==2 and len(set(epochs))==1 and len(accepted_all)>=6,'original baseline predicate inputs incomplete')
env=dict(np=np,math=math,ARM_NAMES=tuple('Joint%d'%i for i in range(1,7)));exec(compile(ast.Module(body=selected,type_ignores=[]),str(original),'exec'),env)
receipt=ev.read(d/'baseline_board_observation.json');now_ns=snapshot_ns;epoch=epochs[0];after=max(epoch,accepted_all[0].header.stamp.to_nsec())
s=env['accepted_stationary_window'](accepted_all,now_sec=now_ns*1e-9,epoch_ns=epoch,after_ns=after,duration_sec=.8,position_epsilon_rad=math.radians(.15),minimum_samples=6,maximum_age_sec=.3,maximum_gap_sec=.25)
ev.require(s['accepted_stamp_ns']==g['accepted_stamp_ns'] and np.max(abs(np.asarray(s['accepted_positions_rad'])-q0))<1e-12,'reconstructed baseline identity differs')
ev.require(s['stationary_window_start_ns']<=ns<=s['stationary_window_end_ns'],'exact baseline image outside original stationary window')
ev.save(P/'baseline_stationary_reconstructed.json',dict(original_source=str(original),original_source_sha256=ev.sha(original),selected_functions=[dict(name=n.name,first_line=n.lineno,last_line=n.end_lineno) for n in selected],now_ns=now_ns,now_source='earliest bag timestamp of exact /bounded_response/snapshot_rgb; original _snapshot_once stamps rospy.Time.now after locked selection',snapshot_bag_stamps_ns=snapshot_receipts,quality_receipt_ns=receipt['receipts_ns']['/charuco/quality'],accepted_receipt_filter='only messages with bag receipt <= snapshot now and source stamp <= selected accepted_stamp',after_ns=after,epoch_ns=epoch,parameters=dict(duration_sec=.8,position_epsilon_rad=math.radians(.15),minimum_samples=6,maximum_age_sec=.3,maximum_gap_sec=.25),result=s,interpretation='Original pure predicate evaluated on archived image-associated accepted window at actual snapshot receipt. Selected q can follow RGB source stamp under original nearest-sample association. Quality callback receipt is not snapshot now. Not a reconstruction of unrecorded live polling or a new motion authorization.'))
ev.require(len(imlist)>0 and len(qlist)>0,'baseline exact raw identity missing')
image_evidence=[]
for mi in imlist:
    stream=io.BytesIO();mi.serialize(stream);image_evidence.append(dict(stamp_ns=mi.header.stamp.to_nsec(),frame_id=mi.header.frame_id,encoding=mi.encoding,height=mi.height,width=mi.width,step=mi.step,is_bigendian=mi.is_bigendian,data_sha256=hashlib.sha256(bytes(mi.data)).hexdigest(),serialized_sha256=hashlib.sha256(stream.getvalue()).hexdigest()))
keys=('stamp_ns','frame_id','encoding','height','width','step','is_bigendian','data_sha256')
ev.require(all(all(x[k]==image_evidence[0][k] for k in keys) for x in image_evidence),'same stamp RGB contains different bytes/shape/encoding')
ev.require(len(set(qmsg_hashes))==1,'same stamp feedback serialized content differs')
ev.save(P/'baseline_duplicate_identity.json',dict(image_occurrences=len(imlist),images=image_evidence,feedback_occurrences=len(qlist),feedback_serialized_hashes=qmsg_hashes,consistent_duplicate=True,retained_occurrence_index=0,source_stamp_ns=ns,nearby_substitution=False))
ev.require(np.max(abs(qlist[0]-q0))<1e-12 and abs(g['accepted_stamp_ns']-ns)<=150000000,'baseline feedback mismatch')
msg=imlist[0];ev.require(msg.encoding in ('rgb8','bgr8'),'baseline encoding');im=np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.step)[:,:msg.width*3].reshape(msg.height,msg.width,3).copy()
if msg.encoding=='rgb8':im=im[:,:,::-1].copy()
e=b.pure_tracker();model=e['RuntimeColorModel'](e['runtime_color_model_evidence'](g['camera_parameters'],'camera_link','/supervisor/camera/color/image_raw'),sdk=b.sdk);ev.require(model.fingerprint==fingerprint,'baseline normalized model mismatch')
t=e['CharucoTracker'].__new__(e['CharucoTracker']);t.detection_scale=3.;t.detection_roi=None;t.detection_roi_padding_px=45.;t.dictionary=b.cv2.aruco.getPredefinedDictionary(b.cv2.aruco.DICT_5X5_100);t.board=b.cv2.aruco.CharucoBoard((12,9),.015,.01125,t.dictionary);t.board.setLegacyPattern(True)
cc,ids=t.detect_charuco_board(im);ev.require(ids is not None and len(ids)>=35 and t.last_edge_clearance_px>=20,'baseline image quality');model.validate_rgb_detection_region(t.last_marker_corners,cc,45.);rv,tv,rms=model.solve(t.board.getChessboardCorners()[ids.ravel()],cc);ev.require(rms<=1.5,'baseline reprojection quality');C0=np.eye(4);C0[:3,:3]=b.cv2.Rodrigues(rv)[0];C0[:3,3]=tv.ravel();C0=b.OPT@C0
ev.save(P/'batch_initial_baseline.json',dict(source=str(gp),source_sha256=ev.sha(gp),stamp_ns=ns,accepted_stamp_ns=g['accepted_stamp_ns'],q_rad=q0.tolist(),q_deg=np.degrees(q0).tolist(),T_camera_board=C0.tolist(),corners=len(ids),rms_px=rms,edge_px=t.last_edge_clearance_px,rgb_sha256=hashlib.sha256(bytes(msg.data)).hexdigest(),corner_ids=ids.ravel().tolist(),source_uv=cc.reshape(-1,2).tolist(),stationary=s))
print('BASELINE_COMPLETE',ns,len(ids),rms)
