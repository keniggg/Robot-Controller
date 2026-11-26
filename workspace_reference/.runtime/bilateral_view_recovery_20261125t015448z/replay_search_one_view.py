"""Frozen request 730, original endpoint checks, no ROS or robot operations."""
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import socket
import sys
import time

def deny(*args, **kwargs):
    raise RuntimeError('OFFLINE_ONLY_NETWORK_FORBIDDEN')
socket.socket.connect = deny
socket.socket.connect_ex = deny
root = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
stage = Path(__file__).resolve().parent
for path in (root/'src/alicia_grasp_modes/src', root/'src/alicia_flexible_grasp_supervisor/src'):
    sys.path.insert(0, str(path))
import alicia_grasp_modes
alicia_grasp_modes.__path__.insert(0, str(stage/'candidate_one_view'))
import numpy as np
from scipy.optimize import minimize  # Import before either identical timed search.
from alicia_grasp_modes.bilateral_unresolved_observation import bind_unresolved_first_side_exploration
from alicia_grasp_modes.reachable_observation_views import generate_reachable_observation_views
from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry
from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk

out = Path(json.loads((stage/'output.json').read_text())['output'])
directory = out/'search_replay_one_view_a01'
directory.mkdir(exist_ok=False)
inputs = json.loads((out/'replay_source/inputs.json').read_text())
source = deepcopy(inputs['source'])
with np.load(str(out/'replay_source/inputs.npz'), allow_pickle=False) as arrays:
    for key in arrays.files:
        assert hashlib.sha256(arrays[key].tobytes()).hexdigest() == inputs['arrays_sha256'][key]
    for key in ('points_base', 'corners_base', 'base_from_tool', 'tool_from_camera', 'center_base'):
        source[key] = arrays[key].copy()
    for key in ('prism_base', 'rgb_valid', 'invalid_integral'):
        source['arrival_projection'][key] = arrays[key].copy()
fk = SerialUrdfFk(Path(inputs['model_path']).read_text(), ['Joint%d'%i for i in range(1, 7)])
assert fk.model_sha256 == inputs['model_sha256']
g = inputs['gripper']
gripper = GripperGeometry(g['max_inner_gap_m'], g['width_safety_margin_per_side_m'],
    np.array(g['finger_box_xyz_m']), np.array(g['palm_box_xyz_m']), .003)
audit = json.loads((Path(inputs['record'])/'keyframes_audits/835cb8c93f01846323341887466fbd78547dd327b031b77fb91f6a1b39e4320d.json').read_text())
trigger = audit['observe_return']['trigger_evidence']
binding = {k: trigger[k] for k in ('request_id', 'generation', 'target_epoch', 'target_track_id', 'snapshot_stamp_ns')}
summary = {}
def plain(value):
    if isinstance(value, np.ndarray): return value.tolist()
    if isinstance(value, np.generic): return value.item()
    raise TypeError(type(value).__name__)
for mode in ('original', 'candidate'):
    args = deepcopy(inputs['solver_args'])
    if mode == 'candidate':
        args['gaps'] = bind_unresolved_first_side_exploration(args['gaps'],
            depth_uncertainty_m=args['depth_uncertainty_m'], source_binding=binding,
            session_version=2, max_observations=1, completed_observations=0)
    start = time.monotonic()
    rows, report = generate_reachable_observation_views(source=deepcopy(source), fk=fk,
        gripper=gripper, **args)
    result = dict(mode=mode, elapsed_wall_sec=time.monotonic()-start,
        rows=rows, report=report, gap_source_binding=binding,
        new_policy_budget={'version':2, 'max_observations':1, 'completed':0},
        budget_configuration='offline comparison using the archived actual one-view budget; not a new live readback',
        moveit_full_paths_tested=False, physical_steps=0, controller_commands=0)
    (directory/(mode+'.json')).write_text(json.dumps(result, indent=2, default=plain, allow_nan=False)+'\n')
    summary[mode] = dict(count=len(rows), status=report.get('status'),
        available_directions=report.get('available_directions'),
        attempted_direction_count=report.get('attempted_direction_count'),
        elapsed_wall_sec=result['elapsed_wall_sec'])
    print(json.dumps({mode:summary[mode]}), flush=True)
(directory/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
