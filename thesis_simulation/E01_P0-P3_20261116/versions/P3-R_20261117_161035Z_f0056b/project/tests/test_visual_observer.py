import numpy as np
import pytest
from visual_observer import VisualObserver,measured_surface_pose,offline_mask_comparison

K=dict(fx=100.,fy=100.,cx=5.,cy=5.)

def inputs():return np.zeros((12,12,3),np.uint8),np.full((12,12),.2,np.float32)

class Backend:
    def __init__(self,available=True):self.available=available;self.calls=0
    def detect(self,bgr,**kwargs):
        self.calls+=1
        if not self.available:return None,None
        mask=np.zeros((12,12),np.uint8);mask[3:9,2:10]=255
        return dict(u=6,v=6,bbox=[2,3,8,6],confidence=.8,label='carton',mask_centroid=[6,6]),mask

def obs(backend,every=5):return VisualObserver('unused','unused','unused',predict_every=every,detector_backend=backend)


def test_real_cadence_has_no_fresh_reused_mask():
    b=Backend();o=obs(b);rgb,d=inputs();r0,m0=o.observe(rgb,d,K,0,0.,0.);r1,m1=o.observe(rgb,d,K,1,1/15,1/15)
    assert b.calls==1 and r0['prediction_is_fresh'] and m0 is not None
    assert r1['prediction_status']=='not_scheduled' and not r1['prediction_is_fresh'] and m1 is None
    assert r1['tracking_status']=='causal_coast_no_new_measurement' and r1['pose_estimate'] is None


def test_no_detection_is_lost_and_pose_missing_not_GT_fallback():
    o=obs(Backend(False));rgb,d=inputs();r,m=o.observe(rgb,d,K,0,0.,0.)
    assert r['prediction_status']=='no_detection' and r['tracking_status']=='lost' and m is None
    assert r['pose_estimate'] is None and r['valid_depth_ratio_in_prediction'] is None
    assert not r['uses_hidden_ground_truth']
    r,_=o.observe(rgb,d,K,1,.2,.2)
    assert r['continuous_visual_loss_sim_s']==pytest.approx(.2)


def test_frame_age_separate_from_processing_wall():
    o=obs(Backend());rgb,d=inputs();r,_=o.observe(rgb,d,K,0,1.,1.2)
    assert r['frame_age_sim_s']==pytest.approx(.2) and r['processing_wall_s']>=0 and r['inference_wall_s']>=0
    assert 'wall seconds' in r['time_domain']


def test_invalid_time_and_frame_order_refused():
    o=obs(Backend());rgb,d=inputs();o.observe(rgb,d,K,0,1.,1.)
    with pytest.raises(ValueError):o.observe(rgb,d,K,0,2.,2.)
    with pytest.raises(ValueError):o.observe(rgb,d,K,1,.9,1.)
    with pytest.raises(ValueError):o.observe(rgb,d,K,1,2.,1.)


def test_optional_event_not_scheduled_and_equal_source_time_allowed():
    b=Backend();o=obs(b);rgb,d=inputs();o.observe(rgb,d,K,0,0.,0.,prediction_scheduled=True)
    r,m=o.observe(rgb,d,K,1,0.,0.,prediction_scheduled=False)
    assert b.calls==1 and r['prediction_status']=='not_scheduled' and m is None


def test_depth_support_not_inferred_from_zeros_or_GT():
    o=obs(Backend());rgb,d=inputs();d[3:6]=0.;s=np.ones(d.shape,bool);s[:2]=False
    r,_=o.observe(rgb,d,K,0,0.,0.,depth_support_mask=s)
    assert r['depth_support_pixels']==120 and r['depth_support_ratio']==pytest.approx(120/144)
    assert r['valid_depth_ratio_in_prediction']==pytest.approx(.5)


def test_visible_surface_pose_is_not_full_object_pose():
    _,d=inputs();mask=np.ones(d.shape,bool);p=measured_surface_pose(d,mask,K)
    assert p['estimate_kind']=='visible_surface_centroid_and_PCA_proxy'
    assert not p['full_object_pose_estimated'] and p['object_quaternion_xyzw'] is None
    assert p['position_camera_optical_m'][2]==pytest.approx(.2)
    assert len(p['orientation_ambiguities'])>=3


def test_depth_pose_missing_without_enough_valid_predictions():
    _,d=inputs();mask=np.zeros(d.shape,bool);mask[0,0]=True
    assert measured_surface_pose(d,mask,K) is None
    d[:]=0.;assert measured_surface_pose(d,np.ones(d.shape,bool),K) is None


def test_offline_evaluation_empty_prediction_counts_miss_not_fake_perfect_mask():
    truth=np.ones((12,12),bool);e=offline_mask_comparison(None,truth,truth)
    assert e['mask_iou']==0. and e['mask_recall']==0. and e['mask_precision'] is None
    assert e['zero_prediction_is_not_fake_mask']


def test_offline_masks_reject_invalid_GT_projection():
    truth=np.ones((12,12),bool)
    with pytest.raises(ValueError):offline_mask_comparison(truth,truth,np.zeros((12,12),bool))


def test_tracker_restarts_without_sharing_trial_identity():
    o=obs(Backend());rgb,d=inputs();a,_=o.observe(rgb,d,K,0,0.,0.);o.reset_tracking();b,_=o.observe(rgb,d,K,0,0.,0.)
    assert a['track_id']==b['track_id']=='p3r-yolo-1' and o.prediction_calls==1


def test_GT_kwargs_not_accepted_by_observer():
    o=obs(Backend());rgb,d=inputs()
    with pytest.raises(TypeError):o.observe(rgb,d,K,0,0.,0.,object_pose_gt=np.eye(4))
