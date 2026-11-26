"""One causal intervention in the MASK-PROP correspondence pool."""
import cv2
import numpy as np

from mask_propagation import causal_tracker
from region_support_q2 import RegionSupportQ2, lab_bins


UNKNOWN, TARGET, CONTEXT = 'unknown', 'target', 'context'


def veto_votes(old_votes, new_votes):
    """Inputs are explicit Q2 votes. Unknown never constitutes a context vote."""
    a,b = np.asarray(old_votes), np.asarray(new_votes)
    if a.shape != b.shape:
        raise ValueError('Unpaired appearance votes')
    return (a != CONTEXT) & (b != CONTEXT)


def pixel_votes(model, pixels):
    """Q2 _estimate's exact target and context expressions, before aggregation."""
    indices = np.asarray(pixels)
    if model.target is None:
        return np.full(indices.shape, UNKNOWN)
    tp, cp = model.target[indices], model.context[indices]
    target = (tp > 0.0) & (tp >= model.odds * cp)
    context = (cp > 0.0) & (cp >= model.odds * tp)
    return np.where(target, TARGET, np.where(context, CONTEXT, UNKNOWN))


class MotionReference:
    """A causal Q2 appearance reference for matching, independent of its gate."""

    def __init__(self, config):
        self.model = RegionSupportQ2(config)
        self.frame_id = None

    def anchor(self, frame_id, bgr, detector_mask):
        self.model.anchor(bgr, detector_mask)
        self.frame_id = frame_id

    def lookup(self, bins, points, image_points):
        votes = np.full(len(points), UNKNOWN)
        if bins is None or self.model.target is None:
            return votes
        # Same finite/in-frame and nearest-even rounding as the original geometry.
        admitted, u, v = image_points(bins.shape, points)
        votes[admitted] = pixel_votes(self.model, bins[v[admitted], u[admitted]])
        return votes


def spread(points):
    if not len(points):
        return {'span_xy_px':None, 'convex_hull_area_px2':None}
    hull = cv2.convexHull(points)
    return {'span_xy_px':np.ptp(points,axis=0).tolist(),
            'convex_hull_area_px2':float(cv2.contourArea(hull))}


def depth_status(hook, cfg, old_frame, new_frame, old_xy, new_xy):
    """Passive per-point extension of the downstream V2 geometry diagnostics."""
    rows = [dict(has_aligned_depth=None, depth_geometry_compatible=None,
                 geometry_reprojection_error_px=None, geometry_depth_error_m=None)
            for _ in old_xy]
    a,b = old_frame,new_frame
    if a.valid_depth is None or b.valid_depth is None:
        return rows
    old_ok,u0,v0 = hook._image_points(a.gray.shape,old_xy)
    new_ok,u1,v1 = hook._image_points(b.gray.shape,new_xy)
    enough = old_ok & new_ok & a.valid_depth[v0,u0] & b.valid_depth[v1,u1]
    for r, present in zip(rows,enough):
        r['has_aligned_depth'] = bool(present)
    if a.pose is None or b.pose is None or a.intrinsics is None or b.intrinsics is None or not enough.any():
        return rows
    projected, z, world_ok = hook._project_unchanged(a,b,old_xy[enough],a.depth[v0[enough],u0[enough]])
    reprojection = np.linalg.norm(projected-new_xy[enough],axis=1)
    dz = np.abs(b.depth[v1[enough],u1[enough]]-z)
    tolerance = np.maximum(cfg['geometric_depth_tolerance_floor_m'],cfg['geometric_depth_tolerance_relative']*z)
    compatible = world_ok & (reprojection <= cfg['geometric_reprojection_max_px']) & (dz <= tolerance)
    for j,i in enumerate(np.flatnonzero(enough)):
        rows[i].update(depth_geometry_compatible=bool(compatible[j]),
                       geometry_reprojection_error_px=float(reprojection[j]) if np.isfinite(reprojection[j]) else None,
                       geometry_depth_error_m=float(dz[j]) if np.isfinite(dz[j]) else None)
    return rows


def motion_tracker(hook, q2_config, apply_veto):
    baseline = causal_tracker(hook)

    class MotionTracker(baseline):
        def __init__(self, config):
            super().__init__(config)
            self.appearance = MotionReference(q2_config)
            self.match_events = {}
            self._bins = {}
            self._active_pool = None

        def step(self, meta, rgb, depth, support, detector_mask):
            frame_id = meta['frame_id']
            if detector_mask is not None:
                if meta['source_step'] > meta['delivery_step'] or not meta['prediction_valid']:
                    raise ValueError('Appearance reference not causally admitted')
                self.appearance.anchor(frame_id,rgb,detector_mask)
            self._bins[frame_id] = lab_bins(rgb,self.appearance.model.n) if self.appearance.model.target is not None else None
            result = super().step(meta,rgb,depth,support,detector_mask)
            self._bins = {frame_id:self._bins[frame_id]}
            return result

        def _track(self, method, meta, frame, detector_mask):
            prev = self.state[method]
            chain = self.chains[method]
            self._active_pool = {
                'reference_frame_id':prev.frame.frame_id if prev is not None and detector_mask is None else None,
                'appearance_reference_frame_id':self.appearance.frame_id,
                'appearance_reference_status':self.appearance.model.anchor_status,
                'detector_anchor_frame_id':self.appearance.frame_id,
                'previous_cumulative_matrix':chain.matrix.tolist() if chain.matrix is not None else None,
                'matches':[],
                'fit':{'pool_count':0,'retained_count':0,'fit_invoked':False,'affine':None,
                       'accepted_inlier_count':None,'returned_inlier_count':None},
            }
            row,mask = super()._track(method,meta,frame,detector_mask)
            event = self._active_pool
            event.update(tracker_reject_reason=row['visual_reject_reason'],diagnostics=row['diagnostics'],
                         transform=self.transform_events[method],
                         candidate_mask_area_px=int(mask.sum()) if mask is not None else None,
                         tracking_update_accepted=bool(row['tracker_valid']),
                         candidate_available=mask is not None,
                         legacy_geometry_ran='stationary_hypothesis_scope' in row['diagnostics'])
            self.match_events[method] = event
            self._active_pool = None
            return row,mask

        def _select_motion_pool(self, previous, current, old_xy, new_xy, fb_errors):
            old_id,new_id = previous.frame.frame_id,current.frame_id
            if old_id not in self._bins or new_id not in self._bins:
                raise AssertionError('Appearance raster is not the actual causal reference frame')
            old_votes = self.appearance.lookup(self._bins[old_id],old_xy,hook._image_points)
            new_votes = self.appearance.lookup(self._bins[new_id],new_xy,hook._image_points)
            retained = veto_votes(old_votes,new_votes) if apply_veto else np.ones(len(old_xy),dtype=bool)
            depth = depth_status(hook,self.cfg,previous.frame,current,old_xy,new_xy)
            for i,(a,b,fb,t0,t1,keep,geometry) in enumerate(zip(old_xy,new_xy,fb_errors,old_votes,new_votes,retained,depth)):
                self._active_pool['matches'].append({
                    'match_id':i,'old_xy':a.tolist(),'new_xy':b.tolist(),'fb_error_px':float(fb),
                    'old_vote':str(t0),'new_vote':str(t1),'kept':bool(keep),
                    'legacy_fit_inlier':None,'fit_inlier':None,'ransac_returned_inlier':None,'fit_residual_px':None,
                    **geometry,
                })
            f = self._active_pool['fit']
            f.update(pool_count=len(old_xy),retained_count=int(retained.sum()),
                     old_pool_spread=spread(old_xy),new_pool_spread=spread(new_xy),
                     old_fit_spread=spread(old_xy[retained]),new_fit_spread=spread(new_xy[retained]))
            return old_xy[retained],new_xy[retained]

        def _fit_pool(self,previous,current,old_xy,new_xy,diagnostics):
            self._active_pool['fit']['fit_invoked'] = True
            return super()._fit_pool(previous,current,old_xy,new_xy,diagnostics)

        def _capture_motion_fit(self, affine, inliers, residual, hit):
            if affine is None or inliers is None or not np.isfinite(affine).all():
                return
            linear = affine[:,:2]
            det = float(np.linalg.det(linear))
            gram = linear.T @ linear
            fit = self._active_pool['fit']
            fit.update(affine=affine.tolist(),determinant=det,scale=float(np.sqrt(det)) if det>0 else None,
                       shear_dot=float(gram[0,1]),accepted_inlier_count=int(hit.sum()),
                       returned_inlier_count=int(np.count_nonzero(inliers)))
            fitted = (r for r in self._active_pool['matches'] if r['kept'])
            for r,bit,raw,error in zip(fitted,hit,inliers.ravel(),residual):
                r.update(fit_inlier=bool(bit),ransac_returned_inlier=bool(raw),
                         fit_residual_px=float(error) if np.isfinite(error) else None)
                if not apply_veto:
                    r['legacy_fit_inlier'] = bool(bit)

    return MotionTracker
