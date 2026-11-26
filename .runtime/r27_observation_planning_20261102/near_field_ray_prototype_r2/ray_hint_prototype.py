"""Finite ray proposals; not IK, a path, or a collision authority."""
import math
import numpy as np
from alicia_flexible_grasp.grasp.gripper_geometry import (
    GRIPPER_CONTRACT_TOLERANCE_M, _stage_boxes, _box_corners)
from alicia_flexible_grasp.grasp.contact_height_margin import evaluate_contact_height_margin
from alicia_flexible_grasp.robot.finger_cad_separation import _PADDING_M, validated_model_matches
from alicia_flexible_grasp.robot.observation_path_guard import gripper_target_overlap

RAY_HINT_POLICY = 'first_sufficient_separation_on_balanced_ray'

def _merge(intervals):
    merged=[]
    for lo,hi in sorted(intervals):
        if lo>hi:continue
        if merged and lo<=merged[-1][1]:merged[-1]=(merged[-1][0],max(hi,merged[-1][1]))
        else:merged.append((lo,hi))
    return merged

def _intersect(first,second):
    return _merge([(max(a,c),min(b,d)) for a,b in first for c,d in second if max(a,c)<=min(b,d)])

def _halfspace(b,s,margin,maximum):
    if s==0.:return [(0.,maximum)] if b>=margin else []
    boundary=(margin-b)/s
    lo,hi=(max(0.,boundary),maximum) if s>0. else (0.,min(maximum,boundary))
    return [(lo,hi)] if lo<=hi else []

def minimum_ray_hint(*,fk,transforms,seed,bound,scene,gripper,opening,geometry,limit,
                     solver_resolution_mm,check,maximum_evaluations):
    """Finite union-of-halfspaces proposals using every pinned CAD vertex.

    Caller has already validated the same-source failure and frozen geometry.
    A positive proposal still needs fresh evidence, IK and complete paths.
    """
    audit=dict(policy=RAY_HINT_POLICY,attempted=True,proposed=False,
        candidate_evaluations=0,extra_proposal_margin_m=GRIPPER_CONTRACT_TOLERANCE_M,
        extra_proposal_margin_source='GRIPPER_CONTRACT_TOLERANCE_M',
        extra_margin_is_not_physical_error_bound=True,full_hull_axes_generated=False)
    check()
    distance=float(np.linalg.norm(seed))
    if not 1e-9<distance<=bound:
        audit['reason']='original balanced ray unavailable';return None,audit
    model=fk.finger_cad_model
    if not validated_model_matches(model,fk.model_sha256):
        raise ValueError('validated finger CAD required for ray hint')
    maximum=min(1.,bound/distance)
    permitted=[(0.,maximum)]; constraints=[];supports=[]
    target=np.asarray(scene.center); target_r=np.asarray(scene.rotation); target_size=np.asarray(scene.size)
    for transform in transforms:
        check()
        rotation=transform[:3,:3]
        axes=np.concatenate((rotation.T,target_r.T,
            np.cross(rotation.T[:,None,:],target_r.T[None,:,:]).reshape(-1,3)))
        norms=np.linalg.norm(axes,axis=1)
        axes=axes[norms>1e-12]/norms[norms>1e-12,None]
        tool_axes=axes@rotation
        for body,center,size in _stage_boxes(transform,gripper,opening,'y','z'):
            check()
            support=float(np.min(_box_corners(center,rotation,size)@scene.normal+scene.offset)-gripper.support_clearance_m)
            support_slope=float(scene.normal@seed);supports.append((support,support_slope))
            permitted=_intersect(permitted,_halfspace(support,support_slope,1e-9,maximum))
            if body!='palm':
                lower=np.full(len(axes),np.inf);upper=np.full(len(axes),-np.inf)
                for part in model._body_components(body):
                    check()
                    projected=part.vertices_at_zero@tool_axes.T
                    shift=opening*(tool_axes@part.velocity_per_opening)
                    lower=np.minimum(lower,projected.min(axis=0)+shift)
                    upper=np.maximum(upper,projected.max(axis=0)+shift)
                padding=_PADDING_M*np.abs(tool_axes).sum(axis=1)
                lower,upper=lower-padding,upper+padding
                middle=axes@(target-transform[:3,3]);radius=np.abs(axes@target_r)@(target_size/2.)
                # Upper-bound the original roundoff reserve for every point
                # on this bounded ray; never subtract a smaller reserve.
                scale=max(np.max(np.abs(target)),np.max(np.abs(transform[:3,3]))+bound,
                    np.max(target_size),np.max(np.abs(lower)),np.max(np.abs(upper)))
                roundoff=64.*np.finfo(float).eps*(1.+float(scale))
                constants=np.r_[middle-radius-upper,lower-middle-radius]-roundoff
                vectors=np.vstack((-axes,axes))
            else:
                middle=axes@(center-target)
                radius=np.abs(axes@rotation)@(size/2.)+np.abs(axes@target_r)@(target_size/2.)
                constants=np.r_[middle-radius,-middle-radius]
                vectors=np.vstack((axes,-axes))
            slopes=vectors@seed
            constraints.append((constants,vectors))
            body_allowed=_merge([interval for b,s in zip(constants,slopes)
                for interval in _halfspace(float(b),float(s),GRIPPER_CONTRACT_TOLERANCE_M,maximum)])
            permitted=_intersect(permitted,body_allowed)
    audit['feasible_ray_intervals']=permitted
    if not permitted:
        audit['reason']='no sufficient ray halfspace intersection';return None,audit
    if permitted[0][0]==0.:
        audit.update(zero_translation_sufficient=True,
            reason='zero translation already satisfies projections; retain original failure without a replacement')
        return None,audit
    # A union of at most two tails per body excludes at most six intervals.
    # Retain every interval; this is not a monotonic bisection assumption.
    if len(permitted)>7:raise ValueError('finite ray interval bound exceeded')
    step=solver_resolution_mm/1000./distance
    for lo,hi in permitted:
        check()
        if audit['candidate_evaluations']>=maximum_evaluations:
            raise TimeoutError('joint placement evaluation limit exhausted')
        alpha=min(hi,lo+step)
        displacement=np.round(alpha*seed,decimals=12)
        rounded_distance=float(np.linalg.norm(displacement))
        if (not np.all(np.isfinite(displacement)) or not math.isfinite(rounded_distance)
                or not 1e-9<rounded_distance<=bound):
            continue
        actual_alpha=float(displacement@seed/(distance*distance))
        target_margins=[float(np.max(b+a@displacement)) for b,a in constraints]
        support_margins=[float(b+scene.normal@displacement) for b,_ in supports]
        if min(target_margins)<GRIPPER_CONTRACT_TOLERANCE_M:continue
        audit['candidate_evaluations']+=1
        proposed=transforms[0].copy();proposed[:3,3]+=displacement
        height=evaluate_contact_height_margin(translation_evidence_limit_m=limit,
            actual_T_base_tool0=proposed,**dict(geometry,planned_T_base_tool0=proposed))
        check()
        height_slack=float(height.get('maximum_symmetric_normal_translation_m',0.))-limit
        if height.get('ok') is not True or min(support_margins+[height_slack])<=1e-9:continue
        accepted=True
        for transform in transforms:
            translated=transform.copy();translated[:3,3]+=displacement
            for body,center,size in _stage_boxes(translated,gripper,opening,'y','z'):
                check()
                rejected,_=gripper_target_overlap(fk,gripper,opening,body,translated,center,size,scene)
                clearance=float(np.min(_box_corners(center,translated[:3,:3],size)@scene.normal+scene.offset))
                if rejected or clearance<gripper.support_clearance_m:accepted=False;break
            if not accepted:break
        check()
        if not accepted:continue
        audit.update(proposed=True,alpha=actual_alpha,translation_base_m=displacement.tolist(),
            translation_distance_m=float(np.linalg.norm(displacement)),contact_height_margin=height,
            minimum_target_projection_margin_m=min(target_margins),
            minimum_rigid_proposal_margin_m=min(target_margins+support_margins+[height_slack]),
            reason='minimum finite ray hint; original independent endpoint kernels passed')
        return displacement,audit
    audit['reason']='ray candidates failed original endpoint or full height evidence gates'
    return None,audit
