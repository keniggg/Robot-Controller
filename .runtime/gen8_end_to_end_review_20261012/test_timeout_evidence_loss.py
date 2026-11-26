"""Offline GEN8 negative-evidence reproduction; no node initialization or I/O.

These tests describe the currently observed defect, not corrected acceptance.
Injected plan tuples replace only MoveIt's algorithm; original planner and
remote response adapters run. Passing means the information loss reproduced.
"""
from copy import deepcopy
import json
from pathlib import Path
from types import MethodType, SimpleNamespace as NS

import pytest

from test_observation_branch_hint import fixture, check
from test_remote_modes import configured, base
from test_silhouette_observation_planning import context


RECORD = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/grasp_records/'
              '20261012T112501.434384Z_ec184365e63145858bb80bea45a03b94')


def install_inert_service(monkeypatch, response):
    calls = []
    monkeypatch.setattr(base.rospy, 'wait_for_service', lambda *a, **k: None)
    def proxy(name, service):
        assert name == '/supervisor/check_observation_pose_strict'
        def call(pose, execute):
            assert execute is False
            calls.append(pose)
            return response
        return call
    monkeypatch.setattr(base.rospy, 'ServiceProxy', proxy)
    return calls


@pytest.mark.parametrize('moveit_error', [-6, -1, -31])
def test_distinct_algorithm_failures_lose_error_code(monkeypatch, moveit_error):
    # MoveItErrorCodes TIMED_OUT, PLANNING_FAILED, NO_IK_SOLUTION, respectively.
    monkeypatch.setattr(base.rospy, 'get_param', lambda name, default=None:
                        'offline-description' if name == '/robot_description' else default)
    planner, manipulator, _, _ = fixture()
    result_tuple = (False, NS(joint_trajectory=NS(points=[])), .8, NS(val=moveit_error))
    manipulator.plan = lambda: result_tuple
    ok, message = check(planner)
    assert not ok
    assert message == ('move_to_pose exception: OBSERVATION_POSE_PLAN_FAILED; '
                       'target xyz=(0.123, -0.456, 2.500)')
    assert planner._last_pose_plan is None and not manipulator.executed_plans
    node = base.RemoteGrasp6DNode.__new__(base.RemoteGrasp6DNode)
    calls = install_inert_service(monkeypatch, NS(success=ok, message=message))
    result, _, _ = node._strict_moveit_evaluation(object(), observation=True)
    assert len(calls) == 1
    assert not result.reachable and result.failure_code == 'MOVEIT_UNREACHABLE'
    assert result.ik_valid is None and result.collision_free is None


def test_complete_two_variant_search_can_overstate_unknown_as_strictly_unreachable(
        configured, monkeypatch, tmp_path):
    node, prepared, _, variant = context(configured, monkeypatch, tmp_path, ordinary=True)
    variants = tuple(deepcopy(variant) for _ in range(2))
    for index, current in enumerate(variants):
        current.update(preference_index=index, camera_roll_offset_deg=15. * index,
                       camera_tilt_offset_deg=45.)
    monkeypatch.setattr(node, '_far_field_observation_variants', lambda *_: (variants, ()))
    node._strict_moveit_evaluation = MethodType(base.RemoteGrasp6DNode._strict_moveit_evaluation, node)
    calls = install_inert_service(monkeypatch, NS(success=False,
        message='move_to_pose exception: OBSERVATION_POSE_PLAN_FAILED; target xyz=(0.200, -0.100, 0.300)'))
    outcome = node._accept_prediction(prepared)
    assert len(calls) == 2
    assert outcome['status'] == 'UNKNOWN_OBSERVATION_NO_SAFE_VIEW'
    runtime = node._stable_variant_runtime[(0, 0)]
    search = runtime['observation_orientation_search']
    assert search['search_complete'] and search['checked_variant_count'] == 2
    assert all(row['failure_code'] == 'MOVEIT_UNREACHABLE' for row in search['variant_results'])
    report = json.loads((tmp_path / 'planning.json').read_text())
    assert report['selected'] is None
    assert not any(message.valid for message in node.rich_plan_pub.messages)
    # This is diagnostics loss only: strict-negative inputs still cannot move.

