"""Read-only render and geometry for one preregistered wrist-axis perturbation."""
import importlib.util
import json
import math
import os
from pathlib import Path
import sys


ROOT = Path(__file__).resolve().parents[2]
PARENT = ROOT.parent / 'SIM-VT-M3-ONLINE-01_20261122T030453Z_7399a9'


def local_module(name, path):
    spec = importlib.util.spec_from_file_location(name, str(path))
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def save(path, value):
    with path.open('x', encoding='utf-8') as f:
        json.dump(value, f, ensure_ascii=False, indent=2, allow_nan=False)
        f.write('\n')


def read(path):
    return json.loads(path.read_bytes())


def render():
    from simulation_validation.appearance_support import WorktopAppearance
    from simulation_validation.evidence import reference
    from simulation_validation.trajectory_component import motion_contact_failure

    destination = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise ValueError('INDEPENDENT_GEOMETRY_REQUIRES_ORIGINAL_ISOLATION')
    vision_path = PARENT / 'source/worktree/simulation_validation/observation_pilot_vision.py'
    runtime = local_module('independent_geometry_vision_environment', vision_path)
    config = runtime.prepare_vision_runtime(PARENT/'configs/observation_vision.json')
    runtime.use_local_caches(destination)
    import cv2
    import mujoco as mj
    import numpy as np

    renderer_source = config['dependencies']['renderer']
    renderer = runtime.load_frozen('indep_frozen_geometry_renderer', renderer_source)
    model_path = ROOT/'models/frozen_scene/model.xml'
    with (PARENT/'supervision/visible_frames.jsonl').open() as stream:
        previous = json.loads(next(stream))
    nominal = read(ROOT/'evidence/historical_nominal_carton_pose.json')
    frozen = read(ROOT/'configs/independent_camera_registration.json')
    model = mj.MjModel.from_xml_path(str(model_path))
    if mj.__version__ != '3.2.3' or runtime.sha(model_path) != config['model_sha256']:
        raise ValueError('INDEPENDENT_GEOMETRY_MODEL_MISMATCH')
    state = mj.MjData(model)
    capture = renderer.Capture(mj, model, state, cv2)
    appearance = WorktopAppearance(capture, ROOT/'configs/appearances/D.json',
                                   model_path, renderer_source['path'])
    names = [f'Joint{i}' for i in range(1, 7)] + ['left_finger', 'right_finger']
    joint_ids = [model.joint(name).id for name in names]
    offsets = model.jnt_qposadr[joint_ids]
    target_offset = model.jnt_qposadr[model.joint('diagnostic_target_free').id]
    old = previous['camera_pose']
    old_rotation = np.asarray(old['rotation_to_base_optical'])
    old_position = np.asarray(old['position_m'])
    results = []

    for spec in frozen['geometry_only_candidates']:
        mj.mj_resetData(model, state)
        q = list(nominal['initial_arm_joint_positions_rad'])
        q[0] += math.radians(spec['joint1_delta_deg'])
        target = nominal['private_object_position_m'] + nominal['private_object_quaternion_wxyz']
        command = [*q, -.025, .025]
        state.qpos[offsets] = command
        state.qpos[target_offset:target_offset+7] = target
        state.ctrl[:] = command
        mj.mj_forward(model, state)
        pairs = []
        for contact in state.contact:
            g1, g2 = contact.geom1, contact.geom2
            body1, body2 = (model.body(model.geom_bodyid[g]).name or 'world' for g in (g1, g2))
            pairs.append(dict(body1=body1,body2=body2,geom1=int(g1),geom2=int(g2),
                              distance_m=float(contact.dist),
                              target_support={body1,body2}=={'diagnostic_target','detected_support'}))
        forbidden = motion_contact_failure(pairs)
        valid_limits = bool(np.all(state.qpos[offsets] >= model.jnt_range[joint_ids,0])
                            and np.all(state.qpos[offsets] <= model.jnt_range[joint_ids,1])
                            and np.all(state.ctrl >= model.actuator_ctrlrange[:,0])
                            and np.all(state.ctrl <= model.actuator_ctrlrange[:,1]))
        appearance.before_render()
        rgb, depth, _overview, projected, visible, meta = capture.capture()
        new = meta['camera_pose']
        new_rot = np.asarray(new['rotation_to_base_optical'])
        new_pos = np.asarray(new['position_m'])
        displacement = new_pos-old_position
        angle = math.degrees(math.acos(float(np.clip((np.trace(old_rotation.T@new_rot)-1)/2,-1,1))))
        if meta['camera_intrinsics']['pixel_convention'] != previous['camera_intrinsics']['pixel_convention']:
            raise ValueError('PIXEL_CONVENTION_CHANGED')
        intrinsics = ('fx','fy','cx','cy','width','height','depth_unit','pixel_convention')
        if any(previous['camera_intrinsics'][key] != meta['camera_intrinsics'][key] for key in intrinsics):
            raise ValueError('GEOMETRY_SCREEN_INTRINSICS_CHANGED')
        valid = (valid_limits and not forbidden and meta['full_projection_area_px'] is not None
                 and meta['visible_area_px'] >= .9*previous['visible_area_px']
                 and (meta['fov_coverage_ratio'] or 0) >= .98)
        artifact = {}
        for name, data in (('projected', projected),('visible',visible),('depth',depth)):
            p=destination/f"{spec['camera_condition_id']}_{name}.npy"
            with p.open('xb') as file:
                np.save(file, data, allow_pickle=False)
            artifact[name] = reference(p)
        png=destination/f"{spec['camera_condition_id']}_RGB.png"
        if not cv2.imwrite(str(png), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)):
            raise RuntimeError('WRIST_GEOMETRY_RGB_WRITE_FAILED')
        artifact['rgb'] = reference(png)
        results.append(dict(**spec, named_robot_reset=dict(zip(names,command)),
            initial_qpos=state.qpos.tolist(),initial_qvel=state.qvel.tolist(),
            initial_ctrl=state.ctrl.tolist(),camera_displacement_m=displacement.tolist(),
            camera_translation_m=float(np.linalg.norm(displacement)),rotation_difference_deg=angle,
            fov_crop_fraction=1-meta['fov_coverage_ratio'] if meta['fov_coverage_ratio'] is not None else None,
            in_scope_geometry=bool(valid), active_contacts=pairs,original_contact_guard=forbidden,
            limit_pass=valid_limits,assets=artifact,**meta))
    capture.close()
    selected = next(r for r in results if r['camera_condition_id']==frozen['pre_registered_single_condition'])
    status = 'PRE_REGISTERED_GEOMETRY_PASS' if selected['in_scope_geometry'] else 'PRE_REGISTERED_GEOMETRY_BLOCKED'
    save(destination/'camera_geometry_receipt.json',dict(status=status,
        selected=selected, rejected_or_comparison_only=[r for r in results if r is not selected],
        previous=dict(camera_pose=old, camera_intrinsics=previous['camera_intrinsics'],
                      projected_area_px=previous['projected_area_px'],visible_area_px=previous['visible_area_px'],
                      full_projection_area_px=previous['full_projection_area_px'],fov_coverage_ratio=previous['fov_coverage_ratio']),
        roi_selection_uses_detector=False, new_mj_step_calls=0, new_yolo_calls=0,
        new_formal_attempts=0, static_provisional=True,
        native_planning_separate=True, model=reference(model_path),
        appearance=reference(ROOT/'configs/appearances/D.json'), registration=reference(ROOT/'configs/independent_camera_registration.json'),
        frozen_parent_visibility=reference(PARENT/'supervision/visible_frames.jsonl')))
    return 0 if status == 'PRE_REGISTERED_GEOMETRY_PASS' else 1


if __name__=='__main__':
    raise SystemExit(render())
