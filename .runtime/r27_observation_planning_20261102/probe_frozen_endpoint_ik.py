#!/usr/bin/python3
"""Read-only IK diagnostic for archived poses; no execution authority."""
import hashlib
import argparse
import json
import os
from pathlib import Path
import sys
import time
from collections import Counter

W = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(W / 'tools'))
from experiment_storage import select


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--start-index', type=int, default=0)
    args = parser.parse_args()
    assert 0 <= args.start_index < 272
    storage = select('ssd')
    root = storage.maintenance_root / 'r27_observation_planning_20261102'
    binding = storage.validate(root)
    destination = root / ('endpoint_ik_readonly_' + str(time.time_ns()))
    destination.mkdir()
    session = storage.ros_log_root / 'full_latest_r26_manual_20261102_r1'
    os.environ.update(storage.environment(destination / 'observer_ros', session=session))
    before_import = time.monotonic()
    import numpy as np
    import rospy
    from sensor_msgs.msg import JointState
    from geometry_msgs.msg import PoseStamped
    from moveit_msgs.msg import RobotState
    from moveit_msgs.srv import GetPositionIK, GetPositionIKRequest
    from tf.transformations import quaternion_from_matrix
    imports_sec = time.monotonic() - before_import
    rospy.init_node('r27_archived_endpoint_ik_readonly', anonymous=True, disable_rosout=True)
    assert rospy.get_param('/gui/joint_direct_mode') is True
    source = storage.archive_root / '20261103T025529.161826Z_54359984afd84f80bec797100fda061a/keyframes_audits/4005ad71f9b7111101335df752eab042d521bc74ff087e9e5755ccde7405839e.json'
    raw = source.read_bytes()
    assert hashlib.sha256(raw).hexdigest() == source.stem
    audit = json.loads(raw)
    diagnostics = audit['observation_failure_diagnostics']
    expected_model = diagnostics['unknown_observation_scheduling']['endpoint_ik_search_hint']['robot_description_sha256']
    assert hashlib.sha256(rospy.get_param('/robot_description').encode()).hexdigest() == expected_model
    variants = diagnostics['observation_candidates']
    ordered = sorted(variants, key=lambda v: v.get('observation_view', {}).get('check_scheduling_index', v.get('preference_index', 0)))
    seed = rospy.wait_for_message('/alicia_d/accepted_joint_states', JointState, timeout=3.)
    assert seed.header.frame_id == 'sdk_measured'
    assert seed._connection_header['callerid'] == '/alicia_d_driver_node'
    assert 0 <= (rospy.Time.now() - seed.header.stamp).to_sec() < .5
    started = time.monotonic()
    deadline = started + 3.
    rospy.wait_for_service('/compute_ik', timeout=.15)
    service = rospy.ServiceProxy('/compute_ik', GetPositionIK)
    rows = []
    for variant in ordered[args.start_index:]:
        remaining = deadline - time.monotonic()
        if remaining <= 0 or len(rows) >= 96:
            break
        transform = np.asarray(variant['base_from_tool'], dtype=float)
        assert transform.shape == (4, 4) and np.all(np.isfinite(transform))
        pose = PoseStamped()
        pose.header.frame_id = 'base_link'
        pose.header.stamp = rospy.Time.now()
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = transform[:3, 3]
        q = quaternion_from_matrix(transform)
        pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = q
        request = GetPositionIKRequest()
        request.ik_request.group_name = 'alicia'
        request.ik_request.ik_link_name = 'tool0'
        request.ik_request.robot_state = RobotState()
        request.ik_request.robot_state.joint_state = seed
        request.ik_request.pose_stamped = pose
        request.ik_request.avoid_collisions = True
        request.ik_request.timeout = rospy.Duration(min(.02, remaining))
        query_started = time.monotonic()
        response = service(request)
        rows.append(dict(preference_index=variant.get('preference_index'),
            error_code=response.error_code.val, elapsed_sec=time.monotonic() - query_started,
            solution=dict(name=list(response.solution.joint_state.name),
                position=list(response.solution.joint_state.position))))
    result = dict(archived_source=str(source), archived_source_sha256=source.stem,
        sorted_candidate_start_index=args.start_index,
        model_sha256=expected_model, dependency_import_sec=imports_sec,
        current_sdk_seed=dict(stamp_ns=seed.header.stamp.to_nsec(), name=list(seed.name), position=list(seed.position)),
        elapsed_sec=time.monotonic() - started, query_count=len(rows),
        error_counts={str(code): count for code, count in Counter(row['error_code'] for row in rows).items()}, rows=rows,
        maximum_start_budget_sec=3., maximum_queries=96, ik_timeout_sec=.02,
        collision_aware=True, diagnostic_only=True, execution_authority=False,
        motion_commands_sent=False, archived_source_freshness_not_restored=True)
    assert rospy.get_param('/gui/joint_direct_mode') is True
    assert hashlib.sha256(rospy.get_param('/robot_description').encode()).hexdigest() == expected_model
    storage.validate(destination, expected=binding)
    output = destination / 'result.json'
    encoded = (json.dumps(result, ensure_ascii=False, indent=2) + '\n').encode()
    output.write_bytes(encoded)
    assert output.read_bytes() == encoded
    print(json.dumps({k: result[k] for k in ('elapsed_sec', 'query_count', 'error_counts', 'dependency_import_sec')}))
    print(str(output))


if __name__ == '__main__':
    main()
