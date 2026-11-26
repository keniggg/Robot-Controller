"""Observation-only YOLO adapter for bounded P3-R offline validation.

No semantic IDs, object dimensions, GT masks, body poses or contact truth enter
this module. A predicted mask is fresh only on scheduled YOLO calls. The optional
PCA result is a visible-surface proxy, never a validated object 6D pose.
"""
from pathlib import Path
import hashlib
import importlib.util
import math
import os
import time
import numpy as np

WEIGHT_SHA256='8aa5ff5112ac9912471323feaba61d3ecc955b91959233d57ba6c41857853ef6'


def sha(p):
    h=hashlib.sha256()
    with Path(p).open('rb') as f:
        for c in iter(lambda:f.read(1048576),b''):h.update(c)
    return h.hexdigest()


def configure_caches(root):
    root=Path(root).resolve();root.mkdir(parents=True,exist_ok=True)
    for key,name in [('YOLO_CONFIG_DIR','yolo_config'),('XDG_CACHE_HOME','cache'),('MPLCONFIGDIR','mpl'),('TORCH_HOME','torch')]:
        d=root/name;d.mkdir(parents=True,exist_ok=True);os.environ[key]=str(d)
    os.environ['PYTHONDONTWRITEBYTECODE']='1'
    return root


def measured_surface_pose(depth_m,mask,intrinsics,support_mask=None,min_depth_m=.03,max_depth_m=2.,minimum_points=12):
    """Return only observed-surface centroid/PCA from measured RGB-D pixels.

    Body-center translation and sign-resolved object orientation are not
    identifiable from this function. No CAD/GT fitting or hidden-surface fill.
    """
    depth=np.asarray(depth_m);mask=np.asarray(mask,bool)
    if depth.ndim!=2 or depth.shape!=mask.shape:raise ValueError('depth_mask_raster_mismatch')
    support=np.ones(depth.shape,bool) if support_mask is None else np.asarray(support_mask)
    if support.dtype!=bool or support.shape!=depth.shape:raise ValueError('invalid_support_raster')
    fx,fy,cx,cy=[float(intrinsics[k]) for k in ['fx','fy','cx','cy']]
    if not np.isfinite([fx,fy,cx,cy]).all() or fx<=0 or fy<=0:raise ValueError('invalid_intrinsics')
    valid=mask&support&np.isfinite(depth)&(depth>min_depth_m)&(depth<max_depth_m)
    v,u=np.nonzero(valid)
    if len(u)<minimum_points:return None
    z=depth[v,u].astype(float);points=np.column_stack(((u-cx)*z/fx,(v-cy)*z/fy,z))
    # One robust median rejection operates entirely on observed points.
    center=np.median(points,axis=0);dist=np.linalg.norm(points-center,axis=1);cut=np.quantile(dist,.95)
    points=points[dist<=cut]
    if len(points)<minimum_points:return None
    center=np.mean(points,axis=0);cov=np.cov(points-center,rowvar=False);values,vectors=np.linalg.eigh(cov);order=np.argsort(values)[::-1];values=values[order];vectors=vectors[:,order]
    if np.linalg.det(vectors)<0:vectors[:,-1]*=-1
    symmetric=bool(values[0]<=1e-15 or values[0]-values[1] <= .1*max(values[0],1e-15) or values[1]<=1e-15)
    return dict(position_camera_optical_m=center.tolist(),orientation_pca_axes_camera_optical=vectors.tolist(),covariance_eigenvalues_m2=values.tolist(),points_used=int(len(points)),frame_convention='camera optical: x right, y down, z forward',estimate_kind='visible_surface_centroid_and_PCA_proxy',full_object_pose_estimated=False,orientation_symmetry_or_degeneracy=symmetric,orientation_ambiguities=['PCA axis sign ambiguity','partial surface and object symmetry','visible centroid is not hidden object center'],object_quaternion_xyzw=None)


class VisualObserver:
    def __init__(self,weight_path,detector_source_path,cache_root,predict_every=5,confidence=.5,iou=.45,imgsz=640,max_coast_s=.5,max_association_px=100.,torch_threads=2,detector_backend=None):
        if isinstance(predict_every,bool) or int(predict_every)!=predict_every or predict_every<1:raise ValueError('invalid_prediction_cadence')
        self.every=int(predict_every);self.max_coast=float(max_coast_s);self.association=float(max_association_px)
        self.last_id=-1;self.last_time=-np.inf;self.track_epoch=0;self.last_detection_sim=None;self.last_uv=None;self.last_box=None;self.loss_start=None;self.max_loss=0.;self.last_scheduled_had_detection=None;self.prediction_calls=0;self.prediction_failures=0
        self.detector=None;self.unavailable_reason=None;self.model_load_wall_s=0.
        self.provenance=dict(adapter_kind='isolated_observation_only_research_adapter',existing_production_detector_reused=True,semantic_class='carton',synthetic_primitives_are_trained_instances=False,predict_every_frames=self.every,confidence=float(confidence),iou=float(iou),imgsz=int(imgsz),device='cpu',GT_inputs=False,tracking_implementation='causal bbox/mask-centroid association; not an accepted deployed tracker',pose_implementation='visible-surface deprojection/PCA proxy; not full object 6D pose')
        if detector_backend is not None:
            self.detector=detector_backend;self.provenance['backend']='explicit_software_test_fixture';return
        configure_caches(cache_root)
        weight_path=Path(weight_path).resolve();source=Path(detector_source_path).resolve()
        self.provenance.update(weight_path=str(weight_path),weight_sha256=sha(weight_path),detector_source_path=str(source),detector_source_sha256=sha(source))
        if self.provenance['weight_sha256']!=WEIGHT_SHA256:raise ValueError('unapproved_checkpoint_identity')
        start=time.perf_counter()
        try:
            import torch
            import ultralytics
            torch.set_num_threads(int(torch_threads))
            module_spec=importlib.util.spec_from_file_location('p3r_frozen_yolov8_detector',source);module=importlib.util.module_from_spec(module_spec);module_spec.loader.exec_module(module)
            self.detector=module.YOLOv8ObjectDetector(str(weight_path),target_class='carton',conf=confidence,iou=iou,device='cpu',imgsz=imgsz,expected_task='segment',require_instance_mask=True)
            self.provenance.update(torch_version=torch.__version__,ultralytics_version=ultralytics.__version__,model_names=self.detector.model.names,actual_model_task=self.detector.model.task,availability='loaded_not_yet_inferred')
        except Exception as exc:
            self.unavailable_reason=repr(exc);self.provenance.update(availability='unavailable',failure=self.unavailable_reason)
        self.model_load_wall_s=time.perf_counter()-start

    def reset_tracking(self):
        self.last_id=-1;self.last_time=-np.inf;self.track_epoch=0;self.last_detection_sim=None;self.last_uv=None;self.last_box=None;self.loss_start=None;self.max_loss=0.;self.last_scheduled_had_detection=None;self.prediction_calls=0;self.prediction_failures=0

    def observe(self,rgb,depth_m,intrinsics,frame_id,acquisition_sim,delivery_sim,depth_support_mask=None,prediction_scheduled=None):
        """All timestamps are declared simulation seconds; processing wall is separate."""
        start=time.perf_counter();rgb=np.asarray(rgb);depth=np.asarray(depth_m)
        if rgb.dtype!=np.uint8 or rgb.ndim!=3 or rgb.shape[2]!=3 or depth.shape!=rgb.shape[:2] or depth.dtype.kind!='f':raise ValueError('RGB_uint8_and_depth_float_meters_required')
        if not isinstance(frame_id,(int,np.integer)) or isinstance(frame_id,bool) or frame_id<=self.last_id:raise ValueError('increasing_frame_id_required')
        if not np.isfinite([acquisition_sim,delivery_sim]).all() or acquisition_sim<0 or acquisition_sim<self.last_time or delivery_sim<acquisition_sim:raise ValueError('explicit_causal_sim_timestamps_required')
        support=np.ones(depth.shape,bool) if depth_support_mask is None else np.asarray(depth_support_mask)
        if support.dtype!=bool or support.shape!=depth.shape:raise ValueError('invalid_depth_support')
        self.last_id=int(frame_id);self.last_time=float(acquisition_sim)
        scheduled=frame_id%self.every==0 if prediction_scheduled is None else bool(prediction_scheduled);mask=None;detection=None;infer_time=None;error=None
        prediction='not_scheduled';status='unobserved'
        if scheduled:
            if self.detector is None:
                prediction='predictor_unavailable';error=self.unavailable_reason;self.last_scheduled_had_detection=False
            else:
                begin=time.perf_counter();self.prediction_calls+=1
                try:
                    detection,raw=self.detector.detect(rgb[:,:,::-1].copy(),preferred_uv=self.last_uv,max_preferred_distance_px=self.association)
                    if detection is not None and raw is not None:
                        mask=np.asarray(raw)>0
                        if mask.shape!=depth.shape or not mask.any():raise ValueError('predicted_mask_raster_or_area_invalid')
                        prediction='predicted_mask';self.last_scheduled_had_detection=True;self.provenance['availability']='executed'
                    else:prediction='no_detection';self.last_scheduled_had_detection=False;self.provenance['availability']='executed'
                except Exception as exc:
                    error=repr(exc);prediction='inference_failed';self.prediction_failures+=1;self.last_scheduled_had_detection=False
                infer_time=time.perf_counter()-begin
        if mask is not None:
            uv=np.array(detection.get('mask_centroid') or [detection['u'],detection['v']],float)
            associated=self.last_uv is not None and np.linalg.norm(uv-np.asarray(self.last_uv))<=self.association and self.last_detection_sim is not None and acquisition_sim-self.last_detection_sim<=self.max_coast
            if not associated:self.track_epoch+=1
            status='tracked' if associated else 'acquired';self.last_uv=uv.tolist();self.last_box=list(detection['bbox']);self.last_detection_sim=float(acquisition_sim)
            if self.loss_start is not None:self.max_loss=max(self.max_loss,acquisition_sim-self.loss_start)
            self.loss_start=None
        elif scheduled or self.last_scheduled_had_detection is False:
            status='lost' if self.detector is not None else 'predictor_unavailable'
            if self.loss_start is None:self.loss_start=float(acquisition_sim)
        elif self.last_detection_sim is not None and acquisition_sim-self.last_detection_sim<=self.max_coast:status='causal_coast_no_new_measurement'
        else:
            status='lost'
            if self.loss_start is None:self.loss_start=float(acquisition_sim)
        loss=0. if self.loss_start is None else max(0.,acquisition_sim-self.loss_start);self.max_loss=max(self.max_loss,loss)
        valid=support&np.isfinite(depth)&(depth>.03)&(depth<2.)
        pred_area=int(mask.sum()) if mask is not None else 0
        denominator=int((mask&support).sum()) if mask is not None else 0
        pose=measured_surface_pose(depth,mask,intrinsics,support) if mask is not None else None
        data=dict(frame_id=int(frame_id),acquisition_sim=float(acquisition_sim),delivery_sim=float(delivery_sim),frame_age_sim_s=float(delivery_sim-acquisition_sim),time_domain='simulation seconds; processing latency separately wall seconds',prediction_scheduled=scheduled,prediction_status=prediction,prediction_is_fresh=mask is not None,inference_wall_s=infer_time,predictor_error=error,tracking_status=status,track_id='p3r-yolo-%d'%self.track_epoch if self.track_epoch else None,tracking_confidence=float(detection['confidence']) if mask is not None else None,predicted_class=detection['label'] if mask is not None else None,predicted_bbox_xywh=list(detection['bbox']) if mask is not None else None,predicted_mask_pixels=pred_area,depth_support_pixels=int(support.sum()),depth_support_ratio=float(support.mean()),depth_support_source='explicit_input_mask' if depth_support_mask is not None else 'ideal_full_raster_support',valid_depth_pixels_in_prediction=int((valid&mask).sum()) if mask is not None else None,valid_depth_ratio_in_prediction=float((valid&mask).sum()/denominator) if denominator else None,valid_depth_denominator='predicted mask intersect explicit support; undefined without fresh prediction',continuous_visual_loss_sim_s=float(loss),longest_visual_loss_sim_s=float(self.max_loss),loss_semantics='causal status from scheduled real YOLO observations; intervals censored by prediction cadence',pose_estimation_status='visible_surface_proxy_only' if pose is not None else 'unavailable_no_valid_predicted_depth',pose_estimate=pose,uses_hidden_ground_truth=False)
        data['processing_wall_s']=time.perf_counter()-start
        return data,mask


def offline_mask_comparison(predicted_mask,ideal_visible_mask,ideal_projected_mask=None):
    """Offline evaluation only. Keep this separate from VisualObserver inputs."""
    gt=np.asarray(ideal_visible_mask,bool)
    if gt.ndim!=2:raise ValueError('GT_2D_mask_required')
    pred=np.zeros(gt.shape,bool) if predicted_mask is None else np.asarray(predicted_mask,bool)
    if pred.shape!=gt.shape:raise ValueError('mask_raster_mismatch')
    intersection=int((pred & gt).sum());union=int((pred|gt).sum());g=int(gt.sum());p=int(pred.sum())
    out=dict(mask_iou=intersection/union if union else None,mask_precision=intersection/p if p else None,mask_recall=intersection/g if g else None,gt_visible_pixels=g,predicted_pixels=p,zero_prediction_is_not_fake_mask=predicted_mask is None,scope='offline truth evaluation only; not a model input')
    if ideal_projected_mask is not None:
        projected=np.asarray(ideal_projected_mask,bool)
        if projected.shape!=gt.shape or np.any(gt&~projected):raise ValueError('invalid_projection_or_visible_subset')
        out.update(gt_projected_pixels=int(projected.sum()),gt_visibility_in_frame=g/int(projected.sum()) if projected.any() else None)
    return out
