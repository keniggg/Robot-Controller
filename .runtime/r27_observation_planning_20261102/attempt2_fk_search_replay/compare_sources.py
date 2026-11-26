"""Fixed-q source-component counterfactuals; no source or motion authority."""
import os
os.environ.update(OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MKL_NUM_THREADS='1',
                  NUMEXPR_NUM_THREADS='1', PYTHONDONTWRITEBYTECODE='1')
import copy
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import socket
import sys
import time
W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
B = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
M = B / 'maintenance/r27_observation_planning_20261102/attempt2_observation_failure'
O = M / 'fk_search_replay_source_comparison_r1'
sys.path.insert(0, str(W / 'tools'))
from experiment_storage import select
storage = select('ssd'); binding = storage.validate(O)
assert not O.exists()

class OfflineSocket(socket.socket):
    def __new__(cls, *a, **kw):
        raise RuntimeError('No socket/ROS/device I/O in source comparison')
socket.socket = OfflineSocket
sys.path[:0] = [str(W / 'src/alicia_grasp_modes/src'),
               str(W / 'src/alicia_flexible_grasp_supervisor/src')]
import numpy as np
from alicia_grasp_modes import reachable_observation_views as views
from alicia_grasp_modes.observe_return_visual import (missing_side_view_gain,
    missing_side_observation_span, missing_side_ray_projection)
from alicia_grasp_modes.observation_arrival_projection import validate_arrival_projection
from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry, evaluate_open_gripper_observation_envelope
from alicia_flexible_grasp.grasp.observation_working_volume import validate_planned_observation_working_volume
from alicia_flexible_grasp.robot.observation_path_guard import (SerialUrdfFk,
    observation_endpoint_support_bound, observation_endpoint_joint_reserve)
from alicia_flexible_grasp.robot.observation_arrival_reserve import arrival_reserve_from_source
from alicia_flexible_grasp.robot.observation_view_guard import validate_observation_support_projection

def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()

def load(name):
    p = M / name
    m = json.loads((p / 'source.json').read_text())
    assert all(v['exact'] for v in m['checks'].values()) and m['arrival_audit_exact']
    assert sha(p / 'source.npz') == m['source_npz_sha256']
    with np.load(p / 'source.npz') as f:
        arrays = {k: f[k].copy() for k in f.files}
    s = copy.deepcopy(m['source'])
    s.update({k: arrays[k] for k in ('points_base', 'corners_base', 'center_base', 'tool_from_camera', 'base_from_tool')})
    s['arrival_projection'] = dict(audit=m['arrival_audit'], **{
        k: arrays[k] for k in ('prism_base', 'rgb_valid', 'invalid_integral')})
    return dict(meta=m, source=s, arrays=arrays,
        ref=dict(path=str(p / 'source.json'), sha256=sha(p / 'source.json'), npz_sha256=sha(p / 'source.npz')))

old, new = load('fk_search_replay_source_attempt1_r1'), load('fk_search_replay_source_r2')
assert old['meta']['model_sha256'] == new['meta']['model_sha256']
assert old['meta']['gripper'] == new['meta']['gripper']
assert old['meta']['joint_error_bounds_rad'] == new['meta']['joint_error_bounds_rad']
assert old['meta']['endpoint_error_bounds_rad'] == new['meta']['endpoint_error_bounds_rad']
model = Path(new['meta']['model_path']); assert sha(model) == new['meta']['model_sha256']
fk = SerialUrdfFk(model.read_text(), ['Joint%d' % i for i in range(1, 7)])
gc = dict(new['meta']['gripper'])
for key in ('finger_size_xyz_m', 'palm_size_xyz_m'):
    gc[key] = np.asarray(gc[key])
gripper = GripperGeometry(**gc)
old_audit = json.loads(Path(old['meta']['source_audit_path']).read_text())
proposal_q = old_audit['selected']['observation_view']['proposal']['q']
action_path = B / ('maintenance/r27_observation_planning_20261102/new_near_field_failure_20261102/'
    'typed_attempt1_terminal_review_r1/recorded_action_goal_terminal_r1.json')
assert sha(action_path) == 'd33c07c03533bef2285a17fa3f7b7c866bb86a99a4e58dd901c373cc99d23806'
action = json.loads(action_path.read_text())
goals = [r for r in action['records'] if r['topic'].endswith('/goal')]
assert len(goals) == 1
goal = goals[0]['message']
goal_names = goal['goal']['trajectory']['joint_names']
goal_positions = goal['goal']['trajectory']['points'][-1]['positions']
command_q = [goal_positions[goal_names.index(name)] for name in fk.names]

def gain_details(gaps, camera, uncertainty, target):
    rows = []
    for index, gap in enumerate(gaps):
        center = np.asarray(gap['target_center_base_m']); jaw = np.asarray(gap['jaw_axis_base'])
        delta = camera - center; initial = np.asarray(gap['initial_camera_origin_base_m']) - center
        for sign in gap['missing_side_signs']:
            span, span_audit = missing_side_observation_span(gap, sign)
            half = .5 * gap['whole_obb_width_m']
            exposed = span * max(0., missing_side_ray_projection(delta, jaw, half, sign))
            previous = span * max(0., missing_side_ray_projection(initial, jaw, half, sign))
            direction = span * (max(0., sign * float(jaw @ delta) / np.linalg.norm(delta))
                - max(0., sign * float(jaw @ initial) / np.linalg.norm(initial)))
            gain = min(exposed - previous, direction)
            rows.append(dict(index=index, angle_deg=gap['angle_deg'], sign=sign,
                span_m=span, span_audit=span_audit, whole_width_m=2 * half,
                exposed_m=float(exposed), previous_m=float(previous), directional_gain_m=float(direction),
                predicted_gain_m=float(gain), margin_over_effective_target_m=float(gain-max(uncertainty,target)),
                beyond_side_plane_m=float(sign * (jaw @ delta) - half)))
    return rows

def arrival_details(bound, q):
    k = bound.camera; m = bound.limits['roi_margin_px']
    normals = np.array([[1,0,0],[-1,0,0],[k['cx']-m,-k['fx'],0],
        [k['width']-1-m-k['cx'],k['fx'],0],[k['cy']-m,0,-k['fy']],
        [k['height']-1-m-k['cy'],0,k['fy']]], dtype=float)
    offsets = np.array([-bound.limits['minimum_depth_m'],bound.limits['maximum_depth_m'],0,0,0,0])
    norm = np.linalg.norm(normals,axis=1); normals /= norm[:,None]; offsets /= norm
    local, jacobian = bound.geometry(q)
    gradients = np.einsum('pij,kj->pki',jacobian,normals)
    nominal = local @ normals.T + offsets
    linear = np.abs(gradients) @ bound.errors
    lower = nominal-linear-bound.remainder[:,None]
    order = ['near','far','left','right','top','bottom']
    result = []
    for axis, label in enumerate(order):
        i = int(np.argmin(lower[:,axis]))
        result.append(dict(halfspace=label, point_index=i, point_kind='obb' if i<8 else 'arrival_prism',
            world_point=bound.points[i].tolist(), nominal_m=float(nominal[i,axis]),
            first_order_m=float(linear[i,axis]), remainder_m=float(bound.remainder[i]),
            lower_m=float(lower[i,axis])))
    return result

def evaluate(dataset, q):
    meta, source = dataset['meta'], dataset['source']; g = source['geometry']
    tool = fk(q); cam = tool @ source['tool_from_camera']
    k = np.array([source['camera'][n] for n in ('fx','fy','cx','cy')])
    width, height = source['camera']['width'], source['camera']['height']
    limits = source['view_limits']['effective_visibility_limits']
    n, d = g['support_normal_base'], g['support_offset_m']
    checks = {}
    def checked(key, function):
        try:
            checks[key] = function()
        except (ValueError, RuntimeError, TypeError, np.linalg.LinAlgError) as exc:
            checks[key] = dict(ok=False, reason=str(exc))
    checked('endpoint_joint_reserve', lambda: observation_endpoint_joint_reserve(fk,q,meta['joint_error_bounds_rad']))
    checked('missing_side_view_gain', lambda: missing_side_view_gain(meta['gaps'],cam[:3,3],meta['depth_uncertainty_m'],
        predicted_gain_target_m=meta['predicted_gain_target_m']))
    checked('working_volume', lambda: validate_planned_observation_working_volume(source['corners_base'],cam,k,width,height,
        snapshot_stamp_ns=source['binding']['snapshot_stamp_ns'],**limits))
    checked('observation_envelope', lambda: asdict(evaluate_open_gripper_observation_envelope(gripper=gripper,
        T_base_tool0=tool,opening_width_m=meta['opening_width_m'],support_normal_base=n,support_offset_m=d,
        obb_center_base=source['center_base'],R_base_obb=g['R_base_obb'],obb_size_xyz_m=g['obb_size_xyz_m'])))
    checked('conditional_endpoint_support', lambda: observation_endpoint_support_bound(fk,q,meta['joint_error_bounds_rad'],
        n,d,gripper,meta['opening_width_m']))
    checked('measured_support_projection', lambda: validate_observation_support_projection(cam,source['points_base'],
        source['center_base'],k,width,height,target_corners_base=source['corners_base'],**limits))
    checked('optical_side_evidence', lambda: views._optical_side_evidence(cam,n,np.asarray(g['R_base_obb']),
        np.asarray(g['obb_size_xyz_m']),meta['side_depth_uncertainty_m']))
    checked('arrival_projection_endpoint', lambda: validate_arrival_projection(source['arrival_projection'],cam,k,width,height,**limits))
    bound = arrival_reserve_from_source(fk,meta['endpoint_error_bounds_rad'],source)
    checked('arrival_error_box_visibility', lambda: bound.audit(q,rgb_valid=source['arrival_projection']['rgb_valid']))
    translation = float(np.linalg.norm(tool[:3,3]-fk(meta['current_joint_positions'])[:3,3]))
    checks['minimum_tool_translation'] = dict(ok=translation>=.015, actual_m=translation, required_m=.015)
    details = gain_details(meta['gaps'],cam[:3,3],meta['depth_uncertainty_m'],meta['predicted_gain_target_m'])
    return dict(q=list(q),checks=checks,failed_gates=[k for k,v in checks.items() if not v['ok']],
        all_original_endpoint_gates_pass=all(v['ok'] for v in checks.values()), gain_details=details,
        best_predicted_gain_m=max(x['predicted_gain_m'] for x in details),
        arrival_critical_points=arrival_details(bound,q), tool_from_camera=source['tool_from_camera'].tolist(),
        camera_origin=cam[:3,3].tolist(), execution_authority=False)

def mixed(components):
    result = copy.deepcopy(new)
    s, m = result['source'], result['meta']
    for part in components:
        if part=='support_plane':
            for k in ('support_normal_base','support_offset_m'):
                s['geometry'][k] = copy.deepcopy(old['source']['geometry'][k])
        elif part=='arrival_prism':
            s['arrival_projection'] = copy.deepcopy(old['source']['arrival_projection'])
        elif part=='gaps':
            m['gaps'] = copy.deepcopy(old['meta']['gaps'])
        elif part=='obb':
            for k in ('corners_base','center_base'):
                s[k] = old['source'][k].copy()
            for k in ('R_base_obb','obb_size_xyz_m'):
                s['geometry'][k] = copy.deepcopy(old['source']['geometry'][k])
        elif part=='measured_support':
            s['points_base'] = old['source']['points_base'].copy()
        elif part=='gap_spans_only':
            for gap in m['gaps']:
                matches = [g for g in old['meta']['gaps'] if abs(g['angle_deg']-gap['angle_deg']) < 1e-10]
                if not matches:
                    continue  # A direction absent from the old evidence keeps its current measurement.
                assert len(matches) == 1
                prior = matches[0]
                for side in ('positive','negative'):
                    for suffix in ('_measured_points','_measured_height_m','_support_height_bounds_m'):
                        gap[side+suffix] = copy.deepcopy(prior[side+suffix])
        else:
            raise ValueError(part)
    return result

started = time.monotonic()
cases = [('all_old',old),('all_current',new)]
for parts in (('support_plane',),('arrival_prism',),('gaps',),('obb',),('measured_support',),
              ('gap_spans_only',),('support_plane','arrival_prism'),
              ('support_plane','arrival_prism','gaps'),('support_plane','arrival_prism','gap_spans_only')):
    cases.append(('current_except_old_'+ '+'.join(parts),mixed(parts)))
rows = []
for name,dataset in cases:
    for q_name,q in [('old_fk_proposal',proposal_q),('recorded_successful_arm_goal',command_q)]:
        rows.append(dict(case=name,q_role=q_name,cross_source_counterfactual_only=name.startswith('current_except'),
                         **evaluate(dataset,q)))
old_eval = next(r for r in rows if r['case']=='all_old' and r['q_role']=='old_fk_proposal')
original_gates = old_audit['selected']['observation_view']['proposal']['endpoint_checks']
old_exact = {key:old_eval['checks'][key] == original_gates[key] for key in
             ('conditional_endpoint_support','arrival_error_box_visibility','missing_side_view_gain')}
assert all(old_exact.values())
old_n = np.asarray(old['source']['geometry']['support_normal_base'])
new_n = np.asarray(new['source']['geometry']['support_normal_base'])
reference = new['source']['center_base']
plane_delta = float(reference@old_n+old['source']['geometry']['support_offset_m']
                    -reference@new_n-new['source']['geometry']['support_offset_m'])
comparison = dict(support_plane_old=old['source']['geometry'], support_plane_current=new['source']['geometry'],
    support_plane_normal_angle_deg=float(np.degrees(np.arccos(np.clip(old_n@new_n,-1.,1.)))),
    old_minus_current_plane_signed_distance_at_current_center_m=plane_delta,
    old_prism_vertex_count=len(old['arrays']['prism_base']),current_prism_vertex_count=len(new['arrays']['prism_base']),
    old_reference_height_m=old['meta']['arrival_audit']['measured_height_m'],
    current_reference_height_m=new['meta']['arrival_audit']['measured_height_m'],
    old_reference_binding=json.loads(old['meta']['arrival_audit']['reference_binding']),
    current_reference_binding=json.loads(new['meta']['arrival_audit']['reference_binding']),
    old_gaps=old['meta']['gaps'],current_gaps=new['meta']['gaps'],
    unchanged_fields={k:old['meta'][k]==new['meta'][k] for k in ('gripper','opening_width_m',
        'joint_error_bounds_rad','endpoint_error_bounds_rad','depth_uncertainty_m','predicted_gain_target_m','effective_gain_target_m')},
    original_selected_three_gates_reproduced_exact=old_exact,
    arm_goal_ref=dict(path=str(action_path),sha256=sha(action_path),goal_id=goal['goal_id']))
result = dict(schema=1,kind='fixed_original_q_source_component_counterfactuals',storage_binding=binding,
    old_source=old['ref'],current_source=new['ref'],source_comparison=comparison,rows=rows,
    elapsed_sec=time.monotonic()-started,script_sha256=sha(__file__),numpy_version=np.__version__,numpy_file=np.__file__,
    python=sys.executable,python_version=sys.version,execution_authority=False,current_freshness_restored=False,
    historical_q_used_for_optimization=False,original_physical_gates_unchanged=True,
    limitations=['Cross-source mixtures isolate numerical sensitivities only; they are not admissible measured sources.',
                 'Recorded arm-goal endpoint is a controller goal, not a claim that hardware has zero following error.',
                 'Every endpoint guard is the original production function; all are evaluated even if an earlier guard rejects.',
                 'No optimization, path, ROS service, device operation or live permission is established.'])

def plain(x):
    if isinstance(x,dict): return {k:plain(v) for k,v in x.items()}
    if isinstance(x,(list,tuple)): return [plain(v) for v in x]
    if isinstance(x,np.ndarray): return x.tolist()
    if isinstance(x,np.generic): return x.item()
    return x
storage.validate(O,expected=binding); O.mkdir(exist_ok=False)
(O/'result.json').write_text(json.dumps(plain(result),indent=2,ensure_ascii=False,allow_nan=False)+'\n')
print(json.dumps(dict(output=str(O),sha256=sha(O/'result.json'),elapsed_sec=result['elapsed_sec'],
    rows=[dict(case=r['case'],q=r['q_role'],failed=r['failed_gates'],gain=r['best_predicted_gain_m'],
        support=r['checks']['conditional_endpoint_support']['minimum_support_clearance_lower_bound_m'],
        arrival_min=min(r['checks']['arrival_error_box_visibility']['halfspace_clearance_lower_bounds_m'])) for r in rows]),
    ensure_ascii=False,indent=2))
