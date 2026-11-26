#!/usr/bin/python3
"""Independent public-input boundary checks without changing the test census."""
from check_registered_ik_curve import *
from dataclasses import replace
import runpy
from alicia_flexible_grasp.grasp import tabletop_geometry_candidates as tg

def main():
    test=C/'src/alicia_flexible_grasp_supervisor/tests/test_gen54_open_aperture_refinement.py'
    env=runpy.run_path(str(test));g,s,gripper,config=env['frozen'].__wrapped__()
    original_geometry_hash=sha(g.object_points_base.tobytes());original_surface_hash=sha(s.points_base.tobytes())
    Q=guard._axis_rotation(g.support_normal_base,math.radians(110.))
    points=(g.object_points_base-g.center_base)@Q.T+g.center_base
    shifted=replace(g,axes_base=Q@g.axes_base,object_points_base=points)
    surface=replace(s,points_base=(s.points_base-g.center_base)@Q.T+g.center_base)
    wrap=env['generate']((shifted,surface,gripper,config));added=[p for p in wrap.proposals if 'open_aperture_refinement'in p.audit]
    assert len(added)==1
    proof=added[0].audit['open_aperture_refinement'];assert proof['original_bracket_angles_deg']==[175.,0.]
    assert abs(added[0].angle_deg-177.5)<1e-12
    assert len(wrap.sampled_angles_deg)==len(set(wrap.sampled_angles_deg))
    rows=[]
    for value in [float('nan'),float('inf'),-1.,0.]:
        cfg=replace(config,angle_step_deg=value);res=env['generate']((g,s,gripper,cfg))
        assert not res.ok and res.failure_code=='TABLETOP_GEOMETRY_INPUT_INVALID'
        rows.append(dict(angle_step=str(value),code=res.failure_code))
    no_surface=tg.generate_tabletop_proposals(g.object_points_base,g.center_base,g.axes_base,g.size_xyz_m,
        -g.support_offset_m*g.support_normal_base,g.support_normal_base,config,refine_obb_neighbor_angles=True)
    assert not no_surface.ok and no_surface.failure_code=='TABLETOP_GEOMETRY_INPUT_INVALID'
    plain=tg.generate_tabletop_proposals(g.object_points_base,g.center_base,g.axes_base,g.size_xyz_m,
        -g.support_offset_m*g.support_normal_base,g.support_normal_base,config)
    assert all('open_aperture_refinement'not in p.audit for p in plain.proposals)
    assert original_geometry_hash==sha(g.object_points_base.tobytes())and original_surface_hash==sha(s.points_base.tobytes())
    result=dict(kind='GEN54_independent_public_refinement_edges',passed=True,diagnostic_only=True,execution_authorized=False,
        wrap_bracket=proof,refined_angle_deg=added[0].angle_deg,unique_sampled_angles=True,invalid_inputs=rows,
        no_surface_refinement_rejected=True,unrefined_no_surface_branch_unchanged=True,original_geometry_and_surface_unmodified=True,
        source_sha256=sha(Path(tg.__file__).read_bytes()),fixture_test_sha256=sha(test.read_bytes()),guard_denied_attempts=attempts)
    p=OUT/'refinement_edge_review.json';p.write_text(json.dumps(result,indent=2,default=serial)+'\n')
    print('OUTPUT',p,'SHA256',sha(p.read_bytes()))
if __name__=='__main__':main()
