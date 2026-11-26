"""Offline, private-network investigation of original frozen endpoint constraints."""
from copy import deepcopy
from pathlib import Path
import gzip
import hashlib
import inspect
import json
import os
import sys
import time

import numpy as np
from scipy.optimize import minimize

W = Path(__file__).resolve().parents[2]
E = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller')
ROOT = E/'ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1'
SOURCE = ROOT/'aligned_grasp_after_joint_r18_r1/review_geometry/sealed_text_evidence.json'
OUTPUT = Path(sys.argv[1])
sys.path[:0] = [str(W/'src/alicia_flexible_grasp_supervisor/src'), str(W/'devel/lib/python3/dist-packages')]
from alicia_flexible_grasp.grasp import contact_joint_placement as helper
from alicia_flexible_grasp.grasp.contact_evidence_wire import decode_contact_evidence_wire
from alicia_flexible_grasp.grasp.contact_height_margin import _contact_translation_intervals, evaluate_contact_height_margin
from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry, _stage_boxes, _box_corners
from alicia_flexible_grasp.robot.observation_path_guard import FrozenObservationScene, SerialUrdfFk, gripper_target_overlap
from alicia_flexible_grasp.robot.pregrasp_compensation import pose_matrix
from alicia_flexible_grasp.robot.stationary_following import ARM_NAMES
import scipy.optimize


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def write(name, value):
    path = OUTPUT/name
    with path.open('x') as stream:
        json.dump(value, stream, indent=2, sort_keys=True, allow_nan=False,
                  default=lambda v: v.tolist() if isinstance(v, np.ndarray) else v.item())
        stream.write('\n')


def load(index):
    text = json.loads(SOURCE.read_bytes())
    retry = text['retries'][index]['payload']
    delivery = next(v for v in text['deliveries'] if v['payload']['plan_id'] == retry['plan_id']
                    and v['payload']['operation'] == 'final_registered_strict_sequence')
    failure = delivery['payload']['precheck']
    ref = failure['contact_failure_replay']['reference']
    path = Path(ref['store_root'])/ref['relative_path']
    encoded = path.read_bytes()
    raw = gzip.decompress(encoded)
    assert hashlib.sha256(encoded).hexdigest() == ref['gzip_sha256']
    assert hashlib.sha256(raw).hexdigest() == ref['object_sha256']
    receipt = json.loads(raw)
    scene = FrozenObservationScene(**{k: np.array(v) if k in ['center', 'normal', 'rotation', 'size'] else v
                                     for k, v in receipt['scene'].items()})
    evidence = json.loads(decode_contact_evidence_wire(receipt['plan_data']['contact_geometry_evidence']))
    goal = pose_matrix(receipt['plan_data']['poses_xyz_xyzw'][2])
    geometry = dict(gripper=GripperGeometry(**receipt['config']['evaluated_gripper']),
        planned_T_base_tool0=goal, contact_center_base=evidence['contact_center_base'],
        contact_height_axis_base=evidence['contact_height_axis_base'],
        contact_height_bounds_m=evidence['contact_height_bounds_m'],
        minimum_contact_overlap_m=evidence['minimum_contact_overlap_m'],
        support_normal_base=scene.normal, support_offset_m=scene.offset, opening_width_m=.05)
    args = dict(failure=failure, plan_id=receipt['binding']['plan_id'],
        source_stamp_ns=receipt['binding']['source_stamp_ns'], goal_pose=receipt['plan_data']['poses_xyz_xyzw'][2],
        support_normal_base=scene.normal, model_xml=receipt['model']['xml'],
        maximum_translation_m=.025-retry['refinement_translation_m'], scene=scene,
        contact_geometry=geometry,
        translation_evidence_limit_m=receipt['config']['grasp']['handeye_translation_max_error_m'],
        deadline_check=lambda: True)
    return args, ref, receipt


def main():
    assert OUTPUT.is_dir()
    index = int(sys.argv[2]) if len(sys.argv) > 2 else 0
    args, ref, receipt = load(index)
    captured = {}
    original = scipy.optimize.minimize
    def capture(*pos, **kw):
        captured['initial'] = np.array(pos[1], copy=True)
        captured['evaluate'] = inspect.getclosurevars(kw['constraints'][0]['fun']).nonlocals['evaluate']
        result = original(*pos, **kw)
        captured['original_result'] = {k: v.tolist() if isinstance(v, np.ndarray) else v for k, v in result.items()}
        return result
    scipy.optimize.minimize = capture
    try:
        proposal, audit = helper.contact_joint_placement(**args)
    finally:
        scipy.optimize.minimize = original
    closure = inspect.getclosurevars(captured['evaluate']).nonlocals
    calls = 0
    def evaluate(d_mm):
        nonlocal calls
        calls += 1
        d = np.asarray(d_mm)/1000.
        intervals = _contact_translation_intervals(
            closure['contact_point']-closure['projection'] @ d,
            closure['height_direction'], closure['normal_direction'],
            closure['band_lo'], closure['band_hi'], closure['minimum_overlap'])
        lower = (closure['gripper'].support_clearance_m-closure['original_support']
                 -float(closure['geometry_normal'] @ d))
        slack = max([min(-max(lo, lower)-closure['limit'], hi-closure['limit'])
                     for lo, hi in intervals] or [-closure['bound']-closure['limit']])
        margins = [float(np.max(b+a @ d)) for b, a in closure['affine']]
        margins.extend(np.asarray(closure['supports'])+float(closure['scene_normal'] @ d))
        margins.append(slack)
        return np.asarray(margins)*1000.
    seed = captured['initial'][:3]
    bound = args['maximum_translation_m']*1000.
    directions = []
    goal = pose_matrix(args['goal_pose'])
    for axes_name, axes in [('base', np.eye(3)), ('tool', goal[:3, :3].T),
                            ('object', args['scene'].rotation.T), ('normal', [args['scene'].normal])]:
        for axis_index, axis in enumerate(axes):
            for sign in (-1., 1.):
                directions.append((axes_name+str(axis_index)+str(int(sign)), sign*np.asarray(axis)))
    starts = [('original', seed), ('zero', np.zeros(3))]
    for fraction in (.3, .65, .95):
        for name, direction in directions:
            point = seed+fraction*bound*direction
            if np.linalg.norm(point) >= bound:
                point *= .99*bound/np.linalg.norm(point)
            starts.append((name+'_'+str(fraction), point))
    rows = []
    start = time.monotonic()
    cpu = time.process_time()
    for name, point in starts:
        before_calls = calls
        result = minimize(lambda x: -x[3], np.r_[point, float(evaluate(point).min())],
            jac=lambda x: np.array([0., 0., 0., -1.]), method='SLSQP',
            bounds=[(-bound, bound)]*3+[(None, None)],
            constraints=[dict(type='ineq', fun=lambda x: evaluate(x[:3])-x[3]),
                         dict(type='ineq', fun=lambda x: bound**2-float(x[:3] @ x[:3]))],
            options=dict(maxiter=48, ftol=1e-7, eps=.0001))
        rows.append(dict(name=name, initial_mm=point, delta_mm=result.x[:3],
            margin_mm=float(evaluate(result.x[:3]).min()), margins_mm=evaluate(result.x[:3]),
            success=bool(result.success), message=result.message,
            iterations=result.nit, calls=calls-before_calls))
    rows.sort(key=lambda row: row['margin_mm'], reverse=True)
    best = rows[0]
    fk = SerialUrdfFk(args['model_xml'], ARM_NAMES)
    command = fk(args['failure']['contact_terminal_failure']['command_endpoint_rad'])
    opening = args['failure']['opening_m']
    checks = []
    delta = best['delta_mm']/1000.
    for name, transform in [('nominal', goal), ('command_rigid_only', command)]:
        transform = transform.copy()
        transform[:3, 3] += delta
        for body, center, size in _stage_boxes(transform, closure['gripper'], opening, 'y', 'z'):
            collision, proof = gripper_target_overlap(fk, closure['gripper'], opening,
                body, transform, center, size, args['scene'])
            checks.append(dict(transform=name, body=body, collision=bool(collision), proof=proof,
                support_clearance_m=float(np.min(_box_corners(center, transform[:3, :3], size)
                    @ args['scene'].normal+args['scene'].offset))))
    proposed = goal.copy()
    proposed[:3, 3] += delta
    height = evaluate_contact_height_margin(
        translation_evidence_limit_m=args['translation_evidence_limit_m'], actual_T_base_tool0=proposed,
        **dict(args['contact_geometry'], planned_T_base_tool0=proposed))
    result = dict(schema=1, diagnostic_only=True, execution_authorized=False,
        physical_execution=False, input_receipt=ref, original_helper_sha256=sha(helper.__file__),
        script_sha256=sha(__file__), original_audit=audit, original_optimizer=captured['original_result'],
        all_starts=rows, best_endpoints=checks, best_height=height,
        resources=dict(wall_sec=time.monotonic()-start, cpu_sec=time.process_time()-cpu, evaluations=calls),
        limitation='Multistart exploration is not proof of global infeasibility. Rigid endpoints do not certify fresh IK or full paths.')
    write('domain_%02d.json' % index, result)
    print(json.dumps(dict(index=index, best=best, height=height.get('ok'),
        endpoint_collisions=[r['collision'] for r in checks], resources=result['resources']),
        default=lambda v: v.tolist() if isinstance(v, np.ndarray) else v.item()), flush=True)


if __name__ == '__main__':
    main()
