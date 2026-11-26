"""Offline timing of the Gen36 aperture callback. No ROS node or services."""
from collections import deque
from copy import deepcopy
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import threading
import time
from unittest.mock import patch

import rosbag
import rospy

root = Path.cwd()
records = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
run = records / 'grasp_records/20261122T110358.776695Z_67e153d0d6644734a7a31efdb0045f3c'
params = json.loads((records / 'ros_log/gen36_direct_sdk_commit_20261122_a01/aperture_replay_parameters.json').read_bytes())
selection = json.loads((run / 'direct_alignment_and_attempt.json').read_bytes())['selection']
spec = importlib.util.spec_from_file_location('mode_aware_offline', root / 'src/alicia_grasp_modes/scripts/mode_aware_grasp_task.py')
task = importlib.util.module_from_spec(spec)
spec.loader.exec_module(task)
origin = 1795345555050000000  # Last pregrasp endpoint log, rounded to its recorded millisecond.
plan_id = 'ee46f6364de86418dfb20635'
with rosbag.Bag(str(run / 'keyframes.bag')) as bag:
    plan = next(m for _, m, _ in bag.read_messages(['/grasp_6d/plan_enriched']) if m.plan_id == plan_id)
    epoch = next(m for _, m, _ in bag.read_messages(['/alicia_d/control_reference_epoch'])).stamp.to_nsec()
    accepted = [m for _, m, t in bag.read_messages(['/alicia_d/accepted_joint_states']) if t.to_nsec() <= origin][-128:]
    sent = [m for _, m, t in bag.read_messages(['/alicia_d/sdk_command']) if t.to_nsec() <= origin][-128:]
    target = next(m for m in reversed([m for _, m, t in bag.read_messages(['/perception/object'])
                                       if t.to_nsec() <= origin]) if m.detected)
gcfg = dict(params['grasp'], contact_height_registration_margin_enabled=True,
            handeye_translation_max_error_m=0.002676767613246, unknown_observe_return_session_timeout_sec=1200.)
parameter = {'/grasp': gcfg, '/robot_description': params['robot_description'], '/grasp_mode/selection': selection,
             '/gui/joint_direct_mode': False, '/grasp_6d/remote/gripper_geometry': params['gripper_geometry'],
             '/robot/strict_execution_controller_sync_max_feedback_age_sec': params['max_age'],
             '/grasp_6d/plan_validity_sec': 240., '/grasp_6d/target_observation_validity_sec': 16.,
             '/grasp/unknown_require_measured_bilateral_contact': gcfg['unknown_require_measured_bilateral_contact']}
rows = []
for trial in range(5):
    n = task.ModeAwareGraspTaskNode.__new__(task.ModeAwareGraspTaskNode)
    n._initialize_mode_boundary()
    n._following_evidence_lock = threading.RLock()
    n._following_epoch_ns = epoch
    n.latest_accepted_joint_state = accepted[-1]
    n._following_accepted_history = deque(accepted, maxlen=128)
    n._following_sdk_history = deque(sent, maxlen=128)
    n._mode_ready = True
    n._mode_bound_selection = n._mode_selection = selection
    n.active = n._bound_target_occlusion_allowed = True  # Fixture mirrors the logged pregrasp occlusion.
    n._bound_execution_plan = deepcopy(plan)
    n._bound_execution_plan_id = plan_id
    n._bound_execution_plan_digest = n._execution_plan_digest(plan)
    n.latest_obj, n.latest_obj_time = target, target.header.stamp
    n.set_state = lambda *args: None  # No ROS publisher.
    clock_start = time.monotonic_ns()
    def now():
        value = origin + time.monotonic_ns() - clock_start
        return rospy.Time(*divmod(value, 1_000_000_000))
    with patch.object(rospy.Time, 'now', side_effect=now), patch.object(rospy, 'get_param', side_effect=parameter.get):
        n._start_direct_contact_budget(plan, gcfg)
        start = time.monotonic_ns()
        ok = n._validate_measured_aperture(plan, gcfg, 0, 'reached contact pregrasp')
        # This nominal run never calls a subsequent stage or a physical action.
        elapsed = time.monotonic_ns() - start
        r = n._last_measured_aperture_sample
        rows.append(dict(ok=ok, elapsed_ns=elapsed, code=r['code'], reason=r.get('reason'), source=accepted[-1].header.stamp.to_nsec()))
print([(r['ok'], round(r['elapsed_ns']/1e6,2), r['code'], r['reason']) for r in rows])
from alicia_flexible_grasp.vision import regular_box_inference as box
files = [Path(task.original.__file__), Path(box.__file__)]
out = Path(__file__).resolve().parent / ('boundary_' + sys.argv[1] + '.json')
with out.open('x') as f:
    json.dump(dict(rows=rows, origin_ns=origin, input_plan=plan_id, raw_hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in files},
                   scope='Reconstructed idle I/O, authority state, local parameters, frozen encoder value and wall-paced replay clock. No ROS, devices, services or motion.'), f, indent=2)
