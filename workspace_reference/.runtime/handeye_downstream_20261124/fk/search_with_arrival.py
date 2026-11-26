"""Offline directed optimization of measured-side exposure under the original arrival bound."""
import ast
import json
import re
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'replay21'))
from fixture import load_kwargs
from alicia_flexible_grasp.robot.observation_arrival_reserve import arrival_reserve_from_source
from alicia_flexible_grasp.robot.stationary_following import SDK_QUANTUM_RAD
from alicia_grasp_modes.observe_return_visual import missing_side_observation_span, missing_side_view_gain

kw = load_kwargs()
source, fk = kw['source'], kw['fk']
limit = fk.limits.copy()
limit[:, 0] += np.asarray(kw['joint_error_bounds_rad']) + SDK_QUANTUM_RAD
limit[:, 1] -= np.asarray(kw['joint_error_bounds_rad']) + SDK_QUANTUM_RAD
reserve = arrival_reserve_from_source(fk, kw['endpoint_error_bounds_rad'], source)
points = reserve.points
camera = reserve.camera
margin = reserve.limits['roi_margin_px']
normals = np.array([[1, 0, 0], [-1, 0, 0],
                    [camera['cx'] - margin, -camera['fx'], 0],
                    [camera['width'] - 1 - margin - camera['cx'], camera['fx'], 0],
                    [camera['cy'] - margin, 0, -camera['fy']],
                    [camera['height'] - 1 - margin - camera['cy'], 0, camera['fy']]])
offsets = np.array([-reserve.limits['minimum_depth_m'], reserve.limits['maximum_depth_m'], 0, 0, 0, 0])
norm = np.linalg.norm(normals, axis=1)
normals = normals / norm[:, None]
offsets = offsets / norm

def batched(q, *, local_points=points, remainder=reserve.remainder, support=None):
    transforms = np.broadcast_to(np.eye(4), (len(q), 4, 4)).copy()
    origins = np.zeros((len(q), 6, 3))
    axes = np.zeros_like(origins)
    for matrix, axis_id, axis in fk.chain:
        transforms = transforms @ matrix
        if axis_id is not None:
            origins[:, axis_id] = transforms[:, :3, 3]
            axes[:, axis_id] = transforms[:, :3, :3] @ axis
            rot = Rotation.from_rotvec(q[:, axis_id:axis_id+1] * axis).as_dcm()
            transforms[:, :3, :3] = transforms[:, :3, :3] @ rot
    cam = transforms @ reserve.mount
    cap = (local_points[None, :, :] - cam[:, None, :3, 3]) @ cam[:, :3, :3]
    local_jac = -np.cross(axes[:, None, :, :], local_points[None, :, None, :] - origins[:, None, :, :])
    local_jac = np.einsum('bnjk,bkl->bnjl', local_jac, cam[:, :3, :3])
    projected = np.einsum('bnji,ki->bnkj', local_jac, normals)
    bound = cap @ normals.T + offsets - np.abs(projected) @ reserve.errors - remainder[:, None]
    values = bound.min(axis=1)
    if support is not None:
        vertices = support._local @ transforms[:, :3, :3].swapaxes(1,2) + transforms[:, None, :3, 3]
        gradients = np.cross(axes[:, None, :, :], vertices[:, :, None, :] - origins[:, None, :, :]) @ support._normal
        height = vertices @ support._normal + support._offset
        lower = height - np.abs(gradients) @ support._epsilon - support._remainder - 1.e-12
        support_slack = lower.min(axis=1) - support._gripper.support_clearance_m
        values = np.c_[values, support_slack]
    return cam[:, :3, 3], values

actual = kw['current_joint_positions']
assert np.max(np.abs(batched(np.array([actual]))[1][0] - reserve.lower_bounds(actual))) < 1e-12
def rows(gap, origin):
    jaw = -np.asarray(gap['jaw_axis_base'])
    plane = np.array(gap['target_center_base_m']) + gap['whole_obb_width_m']/2 * jaw
    vector = origin - plane
    span, _ = missing_side_observation_span(gap, -1)
    return span * (vector @ jaw) / np.linalg.norm(vector, axis=-1)

def main():
    nominal = []
    for line in (HERE/'search_frozen_geometry.log').read_text().splitlines():
        if 'best_finite_plane_m (' in line:
            nominal.append(ast.literal_eval(line.split('best_finite_plane_m ')[-1])[1])
    rng = np.random.RandomState(209)
    start = np.array(actual)
    seeds = {i:[start] + nominal for i in range(len(kw['gaps']))}
    best = {}
    for block in range(16):
        joint = rng.uniform(limit[:,0], limit[:,1], size=(4096, 6))
        for group in np.array_split(joint, 8):
            cam, lower = batched(group)
            for i, gap in enumerate(kw['gaps']):
                gain = rows(gap, cam)
                for penalty in (.005,.02,.10):
                    value = gain + penalty * np.minimum(0.,lower.min(1))
                    idx = int(np.argmax(value))
                    key = (i, penalty)
                    if key not in best or best[key][0] < value[idx]:
                        best[key] = value[idx], group[idx]
    for (i, _), (_, q) in best.items():
        seeds[i].append(q)
    report = []
    for i in [5,8,7,6,4,3,2,0,1]:
        gap = kw['gaps'][i]
        winner = None
        count = 0
        kept = []
        for q0 in seeds[i]:
            if any(np.linalg.norm(v-q0)<.3 for v in kept):
                continue
            kept.append(np.asarray(q0))
            last = [None, None]
            def evaluate(q):
                if last[0] is not None and np.array_equal(q,last[0]):
                    return last[1]
                eps = 1.e-7
                Q = np.tile(q, (7,1))
                Q[1:] += np.eye(6)*eps
                cam, lbs = batched(Q)
                gain = rows(gap,cam)/.005
                v = np.c_[gain, lbs]
                last[:] = [q.copy(), (v[0], ((v[1:]-v[0])/eps).T)]
                return last[1]
            res = minimize(lambda q:-evaluate(q)[0][0], q0, jac=lambda q:-evaluate(q)[1][0],
                           method='SLSQP', bounds=limit.tolist(), constraints=[dict(
                               type='ineq', fun=lambda q:evaluate(q)[0][1:]-1.e-7,
                               jac=lambda q:evaluate(q)[1][1:])], options={'maxiter':100, 'ftol':1.e-10})
            count += 1
            q = res.x
            lower = reserve.lower_bounds(q)
            if not np.all(lower>=0.):
                continue
            camera_origin = (fk(q) @ reserve.mount)[:3, 3]
            gain = float(rows(gap,camera_origin))
            if winner is None or gain>winner['projected_side_m']:
                winner = dict(projected_side_m=gain, q=q.tolist(), original_lower_bounds_m=lower.tolist(),
                              original_arrival=reserve.audit(q,rgb_valid=source['arrival_projection']['rgb_valid']),
                              original_gain=missing_side_view_gain(kw['gaps'],camera_origin,kw['depth_uncertainty_m'],
                                                                   predicted_gain_target_m=kw['predicted_gain_target_m']))
        report.append(dict(gap=i, starts=count, best=winner))
        print(i, count, None if winner is None else (winner['projected_side_m'],winner['original_arrival']['ok'],
                                                     winner['original_gain']['ok']), flush=True)
    (HERE/'search_with_arrival.json').write_text(json.dumps(report,indent=2))


if __name__ == '__main__':
    main()
