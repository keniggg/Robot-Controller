import math
import numpy as np

def evaluate_visibility(projected,visible,depth,far_m=2.):
 p=np.asarray(projected,bool);v=np.asarray(visible,bool);d=np.asarray(depth)
 if p.ndim!=2 or p.shape!=v.shape or p.shape!=d.shape or 0 in p.shape:raise ValueError('same nonempty 2D rasters required')
 if not math.isfinite(far_m) or far_m<=0:raise ValueError('positive finite software evaluation depth bound required')
 if np.any(v&~p):raise ValueError('visible must be subset of projection')
 npix=int(p.sum());nv=int(v.sum());valid=np.isfinite(d)&(d>0)&(d<far_m);n=int((v&valid).sum())
 r=nv/npix if npix else None
 s='out_of_fov_or_no_projection' if not npix else 'fully_occluded' if not nv else 'severe_occlusion' if r<.25 else 'partial_occlusion' if r<.95 else 'fully_visible'
 return dict(projected_pixels=npix,visible_pixels=nv,object_visibility_gt=r,occlusion_ratio=None if r is None else 1-r,valid_depth_pixels=n,valid_depth_ratio=n/nv if nv else None,visibility_state=s,empty_projection_is_occlusion=False,projection_scope='in_frame_projected_target_pixels',projection_domain='in_image_target_projection',target_touches_image_border=bool(p[0,:].any() or p[-1,:].any() or p[:,0].any() or p[:,-1].any()),whole_object_visibility_evaluated=False,valid_depth_range_m=[0.,float(far_m)],valid_depth_range_endpoints='strict',valid_depth_range_source='software evaluation window, not D405 hardware specification')

def observation_record(rgb_path,depth_path,intrinsics,sim_time,wall_time):
 if not math.isfinite(sim_time) or sim_time<0 or not isinstance(wall_time,str) or 'T' not in wall_time:raise ValueError('explicit sim seconds and UTC ISO wall time required')
 return dict(rgb_path=rgb_path,depth_path=depth_path,camera_intrinsics=intrinsics,timestamp_sim=sim_time,timestamp_wall=wall_time,time_domains=dict(timestamp_sim='MuJoCo seconds',timestamp_wall='render UTC ISO8601'),tracking_status=None,tracking_confidence=None,frame_age_sim_sec=0.,frame_age_semantics='same-state ideal replay age, not real-camera/communication latency')
