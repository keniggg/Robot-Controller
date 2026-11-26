"""Opt-in placement correction for a diagnosed palm/target intersection.

One support-normal translation per rejected original candidate, then the whole
original normalizer again. Only measured OBB and the original gripper envelope
are used. This proposes geometry; it never grants motion or changes a gate.
"""
from dataclasses import replace
from functools import wraps
import inspect
import json
from pathlib import Path
from types import MappingProxyType

import numpy as np

from .evidence import reference, write_new


def raised_transform(transform, center, axes, size, normal, palm_center, palm_size, reserve):
    t=np.asarray(transform, dtype=float)
    c,r,s,n,p,ps=[np.asarray(v,dtype=float) for v in (center,axes,size,normal,palm_center,palm_size)]
    if (t.shape!=(4,4) or r.shape!=(3,3) or any(v.shape!=(3,) for v in (c,s,n,p,ps))
            or not all(np.isfinite(v).all() for v in (t,c,r,s,n,p,ps))
            or not np.isfinite(reserve) or reserve<=0 or np.any(s<=0) or np.any(ps<=0)
            or abs(np.linalg.norm(n)-1)>1e-6
            or not np.allclose(t[3], [0,0,0,1], rtol=0, atol=1e-12)
            or any(not np.allclose(a.T@a,np.eye(3),atol=1e-6) or np.linalg.det(a)<0
                   for a in (r,t[:3,:3]))):
        raise ValueError('invalid measured placement geometry')
    target_top=float(c@n+.5*np.abs(r.T@n)@s)
    palm_bottom=float((t[:3,3]+t[:3,:3]@p)@n-.5*np.abs(t[:3,:3].T@n)@ps)
    delta=max(0.,target_top+float(reserve)-palm_bottom)
    result=t.copy();result[:3,3]+=n*delta
    return result,dict(normal_translation_m=delta,target_top_projection_m=target_top,
        original_palm_bottom_projection_m=palm_bottom,palm_target_reserve_m=float(reserve),
        support_normal_base=n.tolist(),orientation_changed=False,target_changed=False)


def install(node, output, *, enabled=False):
    if not enabled: return lambda: None
    from alicia_flexible_grasp.grasp.gripper_geometry import (
        ANALYTICAL_PALM_CENTER_TOOL_XYZ_M, GRIPPER_CONTRACT_TOLERANCE_M)
    output=Path(output);output.mkdir()
    original=node._normalize_tabletop_candidate
    write_new(output/'configuration.json',dict(schema=1,policy='palm_clearance',
        original=reference(inspect.getfile(original)),variant=reference(__file__),
        maximum_proposals_per_original_candidate=1,
        reserve_source='unchanged GRIPPER_CONTRACT_TOLERANCE_M',
        target_source='original prepared measured/inferred OBB, not simulator truth',
        full_original_normalization_repeated=True,safety_gates_changed=False,
        downstream_motion_and_prediction_checks_unchanged=True))
    stream=(output/'events.jsonl').open('x',buffering=1)
    @wraps(original)
    def normalize(prepared,candidate):
        try:return original(prepared,candidate)
        except Exception as exc:
            if (getattr(exc,'code',None)!='GRIPPER_SWEEP_COLLISION'
                    or str(exc)!='palm intrudes into target OBB'):
                raise
            original_reason=str(exc)
        geometry=prepared.geometry
        raised,audit=raised_transform(candidate.T_base_tool0,geometry.center_base,geometry.axes_base,
            geometry.size_xyz_m,geometry.support_normal_base,ANALYTICAL_PALM_CENTER_TOOL_XYZ_M,
            node.gripper_geometry.palm_size_xyz_m,GRIPPER_CONTRACT_TOLERANCE_M)
        if audit['normal_translation_m']<=0:
            # Unresolved collision; rerun unchanged original for the exact error.
            return original(prepared,candidate)
        row=dict(schema=1,source_stamp_ns=prepared.stamp.to_nsec(),
            source_index=candidate.source_index,variant_index=candidate.variant_index,
            original_rejection=original_reason,proposal=audit,
            original_transform=np.asarray(candidate.T_base_tool0).tolist(),
            proposed_transform=raised.tolist(),motion_authorized=False)
        audit_fields=dict(candidate.audit,isolated_candidate_height=audit,
            tool0_translation_base=raised[:3,3].tolist(),
            minimum_finger_support_clearance_m=candidate.minimum_finger_support_clearance_m+audit['normal_translation_m'])
        if 'finger_pair_center_base' in audit_fields:
            audit_fields['finger_pair_center_base']=(np.asarray(audit_fields['finger_pair_center_base'])+
                raised[:3,3]-np.asarray(candidate.T_base_tool0)[:3,3]).tolist()
        changed=replace(candidate,T_base_tool0=raised,
            minimum_finger_support_clearance_m=candidate.minimum_finger_support_clearance_m+audit['normal_translation_m'],
            audit=MappingProxyType(audit_fields))
        try:
            result=original(prepared,changed)
            row['original_geometry_accepted']=True
            return result
        except Exception as exc:
            row.update(original_geometry_accepted=False,rejection_code=getattr(exc,'code',None),rejection=str(exc))
            raise
        finally:
            stream.write(json.dumps(row,allow_nan=False)+'\n')
    node._normalize_tabletop_candidate=normalize
    def restore():
        node._normalize_tabletop_candidate=original
        stream.close()
    return restore
