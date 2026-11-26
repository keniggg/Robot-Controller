"""Declared native interface contrast, no ROS master, device, physics or execution."""
import argparse
import json
import os
from pathlib import Path
import sys
import numpy as np

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(W))
from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.native_moveit import NativeMoveIt

p = argparse.ArgumentParser()
p.add_argument('--criteria', type=Path, required=True)
p.add_argument('--mode', choices=('pose', 'joint'), required=True)
a = p.parse_args()
assert os.environ.get('INTEGRATED_SANDBOX') == '1'
out = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
criteria = json.loads(a.criteria.read_bytes())
source = json.loads(checked_path(criteria['endpoint_replay']).read_bytes())
metadata = json.loads(checked_path(source['input_binding']['metadata']).read_bytes())
candidate = source['output']['candidates'][0]
q0, q1 = metadata['current_joint_positions'], candidate['q']
target = np.asarray(candidate['T_base_tool0'])
assert candidate['model_sha256'] == metadata['model_sha256']
assert candidate['joint_names'] == ['Joint%d' % i for i in range(1, 7)]
base = dict(start=q0, right_finger_position_m=metadata['opening_width_m']/2, objects=[])
native = None
record = dict(mode=a.mode, criteria=reference(a.criteria), fixture_consistent=False,
    model_scene_scope=criteria['scene_scope'], physics_steps=0, execution_calls=0,
    hardware_connected=False, historical_complete_scene_replayed=False)
try:
    native = NativeMoveIt(checked_path(criteria['native_build']),
        checked_path(criteria['parameters']), out/'native', criteria['declared_new_seed'])
    start = native.query(dict(base, operation='check'))
    endpoint = native.query(dict(base, start=q1, operation='check'))
    record['start_check'] = start
    record['endpoint_check'] = endpoint
    error = float(np.max(np.abs(np.asarray(endpoint['tool0_transform']).reshape(4, 4)-target)))
    record['fixture_fk_matrix_max_difference'] = error
    assert error <= 1e-6, 'frozen endpoint/model FK consistency failed'
    record['fixture_consistent'] = True
    assert start['valid'] and endpoint['valid'], 'original FCL/bounds start or endpoint invalid'
    request = dict(base, operation='plan', planning_time_sec=criteria['planning_time_sec'],
        ik_timeout_sec=criteria['ik_timeout_sec'], velocity_scaling=criteria['velocity_scaling'],
        acceleration_scaling=criteria['acceleration_scaling'])
    request['target' if a.mode == 'pose' else 'goal'] = target.reshape(-1).tolist() if a.mode == 'pose' else q1
    record['request'] = request
    record['plan'] = native.query(request)
    box = dict(id='required_collision_negative', type='box', size=[.3, .3, .3],
               transform=target.reshape(-1).tolist())
    collision = native.query(dict(base, start=q1, operation='check', objects=[box]))
    record['collision_negative'] = collision
    assert collision['valid'] is False, 'real FCL blocking collision was not rejected'
    invalid_q = list(q1)
    invalid_q[0] = 100.
    invalid = native.query(dict(base, start=invalid_q, operation='check'))
    record['joint_limit_negative'] = invalid
    assert invalid['valid'] is False, 'original joint bound was not enforced'
    record['measurement_complete'] = True
    record['error'] = None
except BaseException as exc:
    record['measurement_complete'] = False
    record['error'] = dict(type=type(exc).__name__, message=str(exc))
finally:
    if native is not None:
        native.close()
    write_new(out/'results.json', record)
if record['error']:
    raise SystemExit(1)
