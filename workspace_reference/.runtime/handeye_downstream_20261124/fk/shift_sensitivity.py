"""Synthetic translated tableaux from request 21, for numerical sensitivity only."""
import argparse
import json
from copy import deepcopy
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares, minimize
from scipy.spatial.transform import Rotation
from search_with_arrival import HERE, batched, fk, kw, limit, rows, source
from alicia_flexible_grasp.robot.observation_arrival_reserve import arrival_reserve_from_source
from alicia_grasp_modes.observe_return_visual import missing_side_view_gain
from alicia_grasp_modes.reachable_observation_views import (
    evaluate_open_gripper_observation_envelope, observation_endpoint_joint_reserve, observation_endpoint_support_bound,
    observation_following_support_bound, validate_observation_support_projection,
    validate_planned_observation_working_volume, _optical_side_evidence)

from alicia_grasp_modes.observation_endpoint_precompute import PreparedEndpointSupportBound
parser = argparse.ArgumentParser()
parser.add_argument('--require-support', action='store_true')
args = parser.parse_args()
outfile = HERE / ('shift_with_support.json' if args.require_support else 'shift_sensitivity.json')
report = []
normal = np.array(source['geometry']['support_normal_base'])
direction = -np.array(source['center_base'])
direction[2] = 0.
direction -= (direction @ normal) * normal
direction /= np.linalg.norm(direction)
starts = json.loads((HERE/'search_with_arrival.json').read_text())
q0 = np.array(kw['current_joint_positions'])
k = [source['camera'][i] for i in ('fx','fy','cx','cy')]
dims = [source['camera']['width'],source['camera']['height']]
limits = source['view_limits']['effective_visibility_limits']
for millimetres in ((100,125,150,175,200,225) if args.require_support else (30,50,75,100,125,150)):
    shift = direction * millimetres / 1000
    modified = deepcopy(source)
    for key in ('center_base','corners_base','points_base'):
        modified[key] += shift
    modified['base_from_tool'][:3,3] += shift
    modified['geometry']['obb_center_base_m'] = (np.asarray(modified['geometry']['obb_center_base_m'])+shift).tolist()
    projection = modified['arrival_projection']
    projection['prism_base'] = projection['prism_base'] + shift
    plane_support = (PreparedEndpointSupportBound(fk,kw['joint_error_bounds_rad'],normal,modified['geometry']['support_offset_m'],kw['gripper'],kw['opening_width_m']) if args.require_support else None)
    bound = arrival_reserve_from_source(fk,kw['endpoint_error_bounds_rad'],modified)
    # Synthetic geometry alone. Retain source image mask because original camera
    # and surface have identical initial relative pose after this common translation.
    gaps = deepcopy(kw['gaps'])
    for gap in gaps:
        for key in ('target_center_base_m','initial_camera_origin_base_m'):
            gap[key] = (np.array(gap[key])+shift).tolist()
    t0 = fk(q0).copy()
    t0[:3,3] += shift
    def initial_residual(q):
        T = fk(q)
        rotation = Rotation.from_dcm(T[:3,:3].T @ t0[:3,:3]).as_rotvec()
        return np.r_[T[:3,3]-t0[:3,3], rotation]
    initial_seeds = [q0]
    if args.require_support:
        rng = np.random.RandomState(2)
        initial_seeds.extend(rng.uniform(fk.limits[:,0], fk.limits[:,1], (14,6)))
    inverse = min((least_squares(initial_residual, start, bounds=fk.limits.T, gtol=1.e-11, ftol=1.e-11, xtol=1.e-11) for start in initial_seeds), key=lambda r:r.cost)
    initial_error = initial_residual(inverse.x)
    winners = []
    for frozen in starts[:3]:
        i = frozen['gap']
        gap = gaps[i]
        qa = np.array(frozen['best']['q'])
        seeds = [qa, inverse.x, (qa+inverse.x)/2]
        if report:
            seeds.extend(np.array(w['q']) for w in report[-1]['direction_results'] if w['gap']==i)
        best = None
        for seed in seeds:
            last = [None,None]
            def projection_values(q):
                if last[0] is not None and np.array_equal(q,last[0]):
                    return last[1]
                Q = np.tile(q, (7,1))
                eps = 1.e-7
                Q[1:] += np.eye(6)*eps
                cam, clearance = batched(Q,local_points=bound.points, remainder=bound.remainder, support=plane_support)
                val = np.c_[rows(gap,cam)/.005,clearance]
                last[:] = [q.copy(),(val[0],((val[1:]-val[0])/eps).T)]
                return last[1]
            result = minimize(lambda q:-projection_values(q)[0][0], np.clip(seed,limit[:,0],limit[:,1]),
                jac=lambda q:-projection_values(q)[1][0], method='SLSQP', bounds=limit.tolist(),
                constraints=[dict(type='ineq',fun=lambda q:projection_values(q)[0][1:]-.001,
                                      jac=lambda q:projection_values(q)[1][1:])],
                options={'maxiter':80,'ftol':1.e-10})
            q = result.x
            tool = fk(q)
            cam = tool @ modified['tool_from_camera']
            gain = missing_side_view_gain(gaps,cam[:3,3],kw['depth_uncertainty_m'],
                                          predicted_gain_target_m=kw['predicted_gain_target_m'])
            raw = float(rows(gap,cam[:3,3]))
            audit = bound.audit(q, rgb_valid=projection['rgb_valid'])
            if not audit['ok']:
                continue
            if best is not None and best['raw_projected_side_m']>=raw:
                continue
            g=modified['geometry']
            # Additional original endpoint functions with translated scene. These
            # are still synthetic inputs and do not confer any motion authority.
            checks = {}
            calls = {
                'obb_working_volume': lambda:validate_planned_observation_working_volume(modified['corners_base'],cam,k,*dims,snapshot_stamp_ns=modified['binding']['snapshot_stamp_ns'],**limits),
                'open_gripper_envelope': lambda:vars(evaluate_open_gripper_observation_envelope(gripper=kw['gripper'],T_base_tool0=tool,opening_width_m=kw['opening_width_m'],support_normal_base=normal,support_offset_m=g['support_offset_m'],obb_center_base=modified['center_base'],R_base_obb=np.asarray(g['R_base_obb']),obb_size_xyz_m=np.asarray(g['obb_size_xyz_m']))),
                'joint_reserve': lambda:observation_endpoint_joint_reserve(fk,q,kw['joint_error_bounds_rad']),
                'endpoint_support_bound': lambda:observation_endpoint_support_bound(fk,q,kw['joint_error_bounds_rad'],normal,g['support_offset_m'],kw['gripper'],kw['opening_width_m']),
                'measured_support_projection': lambda:validate_observation_support_projection(cam,modified['points_base'],modified['center_base'],k,*dims,target_corners_base=modified['corners_base'],**limits),
                'optical_side': lambda:_optical_side_evidence(cam,normal,np.asarray(g['R_base_obb']),np.asarray(g['obb_size_xyz_m']),kw['side_depth_uncertainty_m'])
            }
            for name,fn in calls.items():
                try:
                    v=fn(); checks[name] = {'ok':bool(v['ok']), 'reason':v.get('reason',v.get('code'))}
                except (ValueError,KeyError,TypeError) as exc:
                    checks[name] = {'ok':False,'reason':str(exc)}
            best = dict(gap=i,q=q.tolist(),raw_projected_side_m=raw,original_gain=gain,
                        original_arrival=audit,other_original_endpoint_gates=checks,
                        physical_path_checked=False)
        if best:
            winners.append(best)
    report.append(dict(hypothesis='only_synthetic_common_table_parallel_translation',shift_mm=millimetres,
        translation_xyz_m=shift.tolist(),target_center_base_m=modified['center_base'].tolist(),
        hypothetical_initial_joint_angles_rad=inverse.x.tolist(),initial_translation_error_m=float(np.linalg.norm(initial_error[:3])),
        initial_rotation_error_rad=float(np.linalg.norm(initial_error[3:])),direction_results=winners))
    print(millimetres,report[-1]['initial_translation_error_m'],[(w['gap'],round(w['raw_projected_side_m']*1000,3),w['original_gain']['ok'],[n for n,g in w['other_original_endpoint_gates'].items() if not g['ok']]) for w in winners],flush=True)
    outfile.write_text(json.dumps(report,indent=2))
