"""Sample three hypothetical start-to-end joint interpolations. No ROS, IK or device IO."""
import hashlib
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'replay21'))
from fixture import load_kwargs
from alicia_flexible_grasp.grasp.gripper_geometry import _box_corners, _stage_boxes


def describe(samples, values, valid=None):
    eligible = np.ones(len(values), dtype=bool) if valid is None else valid
    if not np.any(eligible):
        return None
    idx = np.flatnonzero(eligible)[np.argmin(values[eligible])]
    return dict(value=float(values[idx]), fraction=float(samples[idx]), index=int(idx))


def first(samples, bad):
    indices = np.flatnonzero(bad)
    return None if not len(indices) else dict(index=int(indices[0]),fraction=float(samples[indices[0]]))


def visibility(points, cameras, k, limits, samples):
    local = (points[None, :, :] - cameras[:, None, :3, 3]) @ cameras[:, :3, :3]
    depths = local[:, :, 0]
    depth_ok = np.all((depths >= limits['minimum_depth_m']) & (depths <= limits['maximum_depth_m']), axis=1)
    image = np.array([k['cx'],k['cy']]) - local[:, :, 1:] * np.array([k['fx'],k['fy']]) / depths[:, :, None]
    margin = np.stack([image[:,:,0], k['width']-1-image[:,:,0], image[:,:,1], k['height']-1-image[:,:,1]],axis=2).min(axis=(1,2))
    visible = depth_ok & (margin >= limits['roi_margin_px'])
    failed = first(samples, ~visible)
    if failed:
        i = failed['index']
        failed.update(near_m=float(depths[i].min()),far_m=float(depths[i].max()),margin_px=float(margin[i]))
    return dict(first_failed=failed, all_corners_in_depth_range_count=int(np.sum(depth_ok)),
                visible_count=int(np.sum(visible)), minimum_optical_depth_m=describe(samples,depths.min(axis=1)),
                min_image_margin_px_while_all_depths_in_range=describe(samples,margin,depth_ok),
                any_point_behind_camera_count=int(np.sum(np.any(depths <= 0,axis=1))),
                first_outside_depth_range=first(samples,~depth_ok)), visible


def main():
    kw = load_kwargs()
    witness_file = HERE / 'shift_with_support.json'
    step = next(r for r in json.loads(witness_file.read_text()) if r['shift_mm']==175)
    shift = np.array(step['translation_xyz_m'])
    qstart = np.array(step['hypothetical_initial_joint_angles_rad'])
    source, fk, gripper = kw['source'], kw['fk'], kw['gripper']
    scene = source['geometry']
    normal, offset = np.array(scene['support_normal_base']), scene['support_offset_m']
    assert abs(normal@shift)<1e-12
    arm_corners = np.concatenate([_box_corners(center,np.eye(3),size)
        for _,center,size in _stage_boxes(np.eye(4),gripper,kw['opening_width_m'],'y','z')])
    samples = np.linspace(0.,1.,1001)
    out = []
    limits = source['view_limits']['effective_visibility_limits']
    for w in step['direction_results']:
        qend = np.array(w['q'])
        qs = qstart + samples[:,None]*(qend-qstart)
        tools = np.array([fk(q) for q in qs])
        cams = tools @ source['tool_from_camera']
        common=(cams,source['camera'],limits,samples)
        obb, ov = visibility(source['corners_base']+shift,*common)
        prism, pv = visibility(source['arrival_projection']['prism_base']+shift,*common)
        gripper_points = arm_corners @ tools[:,:3,:3].swapaxes(1,2) + tools[:,None,:3,3]
        clearance = np.min(gripper_points @ normal+offset,axis=1)
        support_ok=clearance>=gripper.support_clearance_m-1.e-9
        row = dict(gap=w['gap'], nominal_probe_count=len(samples), joint_start_rad=qstart.tolist(),
            joint_goal_rad=qend.tolist(),largest_single_joint_delta_rad=float(np.max(np.abs(qend-qstart))),
            obb=obb,prism=prism,support=dict(min_nominal_cad_clearance_m=describe(samples,clearance),
            first_failed=first(samples,~support_ok), passed_count=int(support_ok.sum())),
            all_three_conditions_count=int((ov&pv&support_ok).sum()),
            all_three_conditions_along_entire_sampled_path=bool(np.all(ov&pv&support_ok)))
        out.append(row)
        print(w['gap'],row['largest_single_joint_delta_rad'],obb['first_failed'],obb['min_image_margin_px_while_all_depths_in_range'],
              prism['first_failed'],row['support'],row['all_three_conditions_count'],flush=True)
    report=dict(witness_sha256=hashlib.sha256(witness_file.read_bytes()).hexdigest(),
        mode='offline synthetic scene. Untimed joint-linear interpolation. Parameter is path fraction, not elapsed time.',
        sampling='1000 equal joint-space intervals incl both endpoints, no joint wrap (URDF-limited axes).',
        full_scene_collision_certified=False,moveit_path_supplied=False, robot_motion=False,depth_limits_m=[limits['minimum_depth_m'],limits['maximum_depth_m']],
        image_margin_px=limits['roi_margin_px'],gripper_plane_clearance_m=gripper.support_clearance_m,paths=out)
    (HERE/'straight_paths_175mm.json').write_text(json.dumps(report,indent=2))

if __name__=='__main__':
    main()
