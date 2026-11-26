"""Bounded old-production candidate/admission probe, no task contact motion."""
from copy import deepcopy
import hashlib
import io
import json
from pathlib import Path
import numpy as np
import pytest
import test_gen35_minimal_chain_replay as chain

@pytest.fixture(autouse=True)
def guard(monkeypatch):
    import rospy
    def forbidden(*args, **kwargs):
        raise chain.UnsimulatedExternalCall('unmodeled probe ROS boundary '+repr(args))
    for name in ('init_node','Publisher','Subscriber','Service','ServiceProxy','wait_for_service','set_param'):
        monkeypatch.setattr(rospy,name,forbidden)

@pytest.mark.parametrize('width_m',[.04025,.04050,.04075])
def test_real_generated_frozen_width_probe(monkeypatch,tmp_path,width_m):
    original_scene=chain.ray_scene
    def scene(*args,**kwargs):
        kwargs['width']=width_m
        return original_scene(*args,**kwargs)
    monkeypatch.setattr(chain,'ray_scene',scene)
    c=chain.arrived_same_scene(monkeypatch)
    original=c.remote._generate_tabletop_candidates
    calls=[]
    def capture(*args,**kwargs):
        candidates,diagnostics=original(*args,**kwargs)
        calls.append(dict(candidate_count=len(candidates),diagnostics=deepcopy(diagnostics)))
        return candidates,diagnostics
    monkeypatch.setattr(c.remote,'_generate_tabletop_candidates',capture)
    report=dict(width_m=width_m,generation_ok=False,frozen=False,selection_qualifies=False,
        physical_grasp_success=False,live_ros_contacted=False,contact_motion_executed=False)
    try:
        candidates=chain.same_source_contact(c)
        report['generation_ok']=bool(candidates)
        chain.accepted_same_scene(c,monkeypatch,tmp_path)
        frozen=chain.frozen_same_scene(c,monkeypatch)
        from alicia_flexible_grasp.grasp.gripper_geometry import _box_corners,ANALYTICAL_FINGER_PAIR_CENTER_TOOL_XYZ_M
        from alicia_flexible_grasp.grasp.rich_plan_integrity import pose_values,compute_plan_id
        from tf.transformations import quaternion_matrix
        values=pose_values(frozen.poses[2]);T=quaternion_matrix(values[3:]);T[:3,3]=values[:3]
        geom=frozen.object_geometry;values=pose_values(geom.pose_base);R=quaternion_matrix(values[3:])[:3,:3]
        vertices=_box_corners(np.asarray(values[:3]),R,np.asarray([geom.size_xyz_m.x,geom.size_xyz_m.y,geom.size_xyz_m.z]))
        center=T[:3,3]+T[:3,:3]@ANALYTICAL_FINGER_PAIR_CENTER_TOOL_XYZ_M
        y=(vertices-center)@T[:3,1];clear=[.025+float(min(y)),.025-float(max(y))]
        assert compute_plan_id(frozen)==frozen.plan_id
        encoded=io.BytesIO();frozen.serialize(encoded);(tmp_path/'frozen_plan.rosmsg').write_bytes(encoded.getvalue())
        (tmp_path/'frozen_plan.txt').write_text(str(frozen))
        report.update(frozen=True,plan_id=frozen.plan_id,required_open_width_m=frozen.required_open_width_m,
            nominal_side_clearances_m=clear,projection_after_plus3mm_m=[clear[0]-.003,clear[1]+.003],
            projection_after_minus3mm_m=[clear[0]+.003,clear[1]-.003],
            selection_qualifies=bool(.0005<min(clear)<.003),
            full_plan_message_sha256=hashlib.sha256(encoded.getvalue()).hexdigest(),
            contact_motion_count=0,observation_motion_count=len(c.motion))
    except Exception as exc:
        report.update(error_type=type(exc).__name__,error=str(exc))
    finally:
        report['actual_generation_calls']=calls
        (tmp_path/'width_probe.json').write_text(json.dumps(report,ensure_ascii=False,indent=2,default=str)+'\n')
    assert calls
