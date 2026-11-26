"""Replay a sealed pregrasp and compare pure geometry calculations."""
import hashlib
import importlib.util
import json
from pathlib import Path
from statistics import median
import time
from unittest.mock import patch

import rosbag
from alicia_flexible_grasp.grasp import contact_execution as baseline
from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk


record = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
run = record / 'grasp_records/20261122T110358.776695Z_67e153d0d6644734a7a31efdb0045f3c'
params = json.loads((record / 'ros_log/gen36_direct_sdk_commit_20261122_a01/aperture_replay_parameters.json').read_bytes())
root = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location(baseline.__package__ + '.offline_candidate', root / 'contact_execution.py')
candidate = importlib.util.module_from_spec(spec)
spec.loader.exec_module(candidate)
plan_id = 'ee46f6364de86418dfb20635'
with rosbag.Bag(str(run / 'keyframes.bag')) as bag:
    plan = next(m for _, m, _ in bag.read_messages(['/grasp_6d/plan_enriched']) if m.plan_id == plan_id)
    state = next(m for _, m, _ in bag.read_messages(['/grasp/state'])
                 if m.state == 'FAILED' and 'MEASURED_APERTURE' in m.message)
    end_ns = state.header.stamp.to_nsec()
    samples = [(m, t.to_nsec()) for _, m, t in bag.read_messages(['/alicia_d/accepted_joint_states'])
               if end_ns - 1_000_000_000 <= t.to_nsec() <= end_ns]
    epochs = [m.stamp.to_nsec() for _, m, _ in bag.read_messages(['/alicia_d/control_reference_epoch'])]
    action_results = [(m.status.status, m.result.error_code, m.header.stamp.to_nsec())
                      for _, m, _ in bag.read_messages(['/alicia_controller/follow_joint_trajectory/result'])]

packet = samples[-1][0]
assert packet.header.frame_id == 'sdk_measured'
assert len(set(epochs)) == 1 and epochs[0] < plan.header.stamp.to_nsec() < packet.header.stamp.to_nsec() < end_ns
joints = dict(zip(packet.name, packet.position))
names = tuple('Joint%d' % i for i in range(1, 7))
fk = SerialUrdfFk(params['robot_description'], names)
actual = fk([joints[n] for n in names])
assert fk.model_sha256 == '7812d6b69e854ed9f37b4e3cbd813ecd53dab3504065b2d04d287abc6fd852e0'
opening = joints['right_finger']
cases = {'original': baseline, 'candidate': candidate}
report = dict(plan_id=plan_id, failed_state_stamp_ns=end_ns, epoch_ns=epochs[0], action_results=action_results,
              measured_opening_m=opening, source_pose_count=len({tuple(m.position) for m, _ in samples}),
              accepted_samples=[dict(stamp_ns=m.header.stamp.to_nsec(), bag_stamp_ns=t) for m, t in samples],
              geometry={}, sha256={}, trials=[])
for name, mod in cases.items():
    report['sha256'][name] = hashlib.sha256(Path(mod.__file__).read_bytes()).hexdigest()

for i in range(6):
    order = ('original', 'candidate') if i % 2 == 0 else ('candidate', 'original')
    for name in order:
        mod = cases[name]
        with patch.object(mod, 'decode_contact_evidence', wraps=mod.decode_contact_evidence) as decode:
            start = time.monotonic_ns()
            evaluate = mod.plan_current_stage_cad_evaluator(plan, params['gripper_geometry'], opening, 0,
                        require_measured_bilateral_contact=params['grasp']['unknown_require_measured_bilateral_contact'])
            result = evaluate(actual)
            elapsed_ns = time.monotonic_ns() - start
        if name in report['geometry']:
            assert report['geometry'][name] == result
        report['geometry'][name] = result
        report['trials'].append(dict(round=i, implementation=name, elapsed_ns=elapsed_ns, decodes=decode.call_count))
assert report['geometry']['original'] == report['geometry']['candidate']
for name in cases:
    values = [r['elapsed_ns'] / 1e6 for r in report['trials'] if r['implementation'] == name]
    print(name, 'local geometry ms', 'median', round(median(values), 2), 'range', round(min(values), 2), round(max(values), 2))
report['scope'] = 'Same sealed plan and SDK pose, local evaluator construction and CAD only. No live authority or motion.'
(root / 'replay.json').write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + '\n')
print('geometry reports equal', report['geometry']['candidate']['code'], 'samples', len(samples))
