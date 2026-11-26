"""Checker failures stay non-executable and retain their original cause."""
from dataclasses import asdict, replace
import json
import threading

import pytest

import test_grasp6d_pipeline as pipeline_fixture
import test_remote_grasp6d_streaming as streaming_fixture
import test_grasp_task_sequence as task_fixture
from test_remote_modes import configured
from test_silhouette_observation_remote import request as silhouette_request
from alicia_flexible_grasp.grasp.grasp6d_pipeline import (
    MoveItResult, bounded_moveit_select, moveit_check_accounting,
    moveit_check_failure_summary,
)


@pytest.mark.parametrize('hard_state', [
    'collision_free', 'within_joint_limits', 'ik_valid', 'planning_success'])
def test_structured_physical_rejection_is_a_completed_check(hard_state):
    selection = bounded_moveit_select(
        [pipeline_fixture.scored_candidate(0, 0.)],
        lambda _: pipeline_fixture.failed_moveit_result(hard_state))
    assert selection.selected is None
    assert moveit_check_accounting(selection) == dict(
        attempted_count=1, completed_count=1, exception_count=0,
        invalid_result_count=0, incomplete_result_count=0, unchecked_count=0)
    assert selection.checked[0].moveit_check_diagnostic is None


@pytest.mark.parametrize('code,completed', [
    ('MOVEIT_UNREACHABLE', 1), ('MOVEIT_CHECK_ERROR', 0), ('MOVEIT_TIMEOUT', 0),
    ('OBSERVATION_START_FOLLOWING_SUPPORT_INVALID', 1),
    ('OBSERVATION_FOLLOWING_SUPPORT_INVALID', 1),
    ('OBSERVATION_REFERENCE_UNAVAILABLE', 0),
    ('OBSERVATION_PLANNING_TIMEOUT', 0), ('OBSERVATION_SEARCH_INCOMPLETE', 0)])
def test_valid_negative_return_preserves_business_or_incomplete_semantics(code, completed):
    selection = bounded_moveit_select([pipeline_fixture.scored_candidate(0, 0.)],
        lambda _: MoveItResult(False, 0., 0., 'original reason', failure_code=code))
    counts = moveit_check_accounting(selection)
    assert counts['completed_count'] == completed
    assert counts['incomplete_result_count'] == 1 - completed
    assert counts['invalid_result_count'] == counts['exception_count'] == 0
    assert selection.checked[0].moveit_result.failure_code == code
    assert selection.selected is None


def test_mixed_checker_failures_preserve_a_real_success_and_exact_partition():
    candidates = [pipeline_fixture.scored_candidate(i, float(i)) for i in range(5)]
    def check(candidate):
        if candidate.track_id == 0:
            raise ValueError('compressed contact evidence wire payload is oversized')
        if candidate.track_id == 1:
            return None
        if candidate.track_id == 2:
            return MoveItResult(False, 0., 0., 'offline transport failure',
                                failure_code='MOVEIT_CHECK_ERROR')
        if candidate.track_id == 3:
            return pipeline_fixture.failed_moveit_result('ik_valid')
        return pipeline_fixture.reachable_moveit_result(.2, .1)
    selection = bounded_moveit_select(candidates, check, top_n=5)
    assert selection.selected.track_id == 4
    assert [c.track_id for c in selection.reachable] == [4]
    assert moveit_check_accounting(selection) == dict(
        attempted_count=5, completed_count=2, exception_count=1,
        invalid_result_count=1, incomplete_result_count=1, unchecked_count=0)
    assert selection.checked[0].moveit_result is None
    assert selection.checked[1].moveit_result is None
    diagnostic = selection.checked[0].moveit_check_diagnostic
    assert diagnostic.exception_type == 'builtins.ValueError'
    assert diagnostic.message == 'compressed contact evidence wire payload is oversized'
    assert diagnostic.traceback_locations[-1][1] == 'check'
    assert diagnostic.traceback_locations[-1][2] > 0
    assert 'builtins.ValueError' in moveit_check_failure_summary(selection)


def test_post_check_joint_delta_rejection_is_still_completed():
    selection = bounded_moveit_select([pipeline_fixture.scored_candidate(0, 0.)],
        lambda _: pipeline_fixture.reachable_moveit_result(2., 2.), max_joint_delta_rad=1.)
    assert selection.selected is None
    assert selection.checked[0].moveit_result.failure_code == 'MOVEIT_JOINT_DELTA_LIMIT'
    assert moveit_check_accounting(selection)['completed_count'] == 1


@pytest.mark.parametrize('broken_text', [False, True])
def test_exception_diagnostic_is_bounded_and_cannot_hide_the_original_failure(broken_text):
    class BrokenError(ValueError):
        @property
        def code(self):
            if broken_text:
                raise RuntimeError('code property unavailable')
            return 'INPUT_CONTRACT_' + 'c' * 300
        def __str__(self):
            if broken_text:
                raise RuntimeError('message formatting unavailable')
            return 'm' * 6000
    def nested(depth):
        if depth:
            return nested(depth - 1)
        private_local = 'MUST_NOT_APPEAR_IN_DIAGNOSTICS'
        raise BrokenError(private_local)
    selection = bounded_moveit_select([pipeline_fixture.scored_candidate(0, 0.)],
                                     lambda _: nested(20))
    assert selection.selected is None
    diagnostic = asdict(selection.checked[0].moveit_check_diagnostic)
    assert diagnostic['exception_type'].endswith('BrokenError')
    assert len(diagnostic['message']) <= 2048
    assert len(diagnostic['exception_code']) <= 128
    assert len(diagnostic['traceback_locations']) <= 8
    assert all(len(location) == 3 for location in diagnostic['traceback_locations'])
    assert 'MUST_NOT_APPEAR_IN_DIAGNOSTICS' not in json.dumps(diagnostic)
    assert moveit_check_accounting(selection)['exception_count'] == 1


def test_typed_cancellation_propagates_to_the_existing_owner_without_classifying_candidates():
    cancelled = streaming_fixture.remote_node.StreamResultCancelled('TARGET_PROCESSING_PENDING')
    calls = []
    def check(candidate):
        calls.append(candidate.track_id)
        raise cancelled
    with pytest.raises(type(cancelled)) as caught:
        bounded_moveit_select([pipeline_fixture.scored_candidate(i, float(i)) for i in range(2)],
            check, cancellation_exceptions=(type(cancelled),))
    assert caught.value is cancelled
    assert calls == [0]
    # The same text in an unrelated exception never acquires cancellation authority.
    def unrelated(_):
        raise RuntimeError('TARGET_PROCESSING_PENDING')
    result = bounded_moveit_select([pipeline_fixture.scored_candidate(0, 0.)], unrelated,
                                  cancellation_exceptions=(type(cancelled),))
    assert moveit_check_accounting(result)['exception_count'] == 1


def test_original_continuation_deadline_keeps_its_unchecked_tail_after_error():
    continuation = iter((True, False))
    def check(_):
        raise ValueError('failed before a conclusive result')
    result = bounded_moveit_select([pipeline_fixture.scored_candidate(i, float(i)) for i in range(2)],
        check, continue_checking=lambda: next(continuation),
        continuation_stop_reason='NEAR_FIELD_DIRECT_TIMEOUT')
    assert result.terminated_early
    assert result.termination_reason == 'NEAR_FIELD_DIRECT_TIMEOUT'
    assert moveit_check_accounting(result)['exception_count'] == 1
    assert moveit_check_accounting(result)['unchecked_count'] == 1


def test_original_audit_and_task_preserve_exception_lineage_and_non_executable_terminal(tmp_path, monkeypatch):
    node, prepared, old_selection, _, local_funnel, _ = (
        streaming_fixture.promotion_transaction_node(tmp_path))
    try:
        candidate = old_selection.checked[0]
        candidate = replace(candidate, moveit_result=None, final_score=None,
            latest_safety=replace(candidate.latest_safety,
                                  quaternion_xyzw=candidate.variant_quaternion_xyzw))
        def check(_):
            raise ValueError('compressed contact evidence wire payload is oversized')
        selection = bounded_moveit_select([candidate], check)
        assert len(selection.checked) == 1
        assert moveit_check_accounting(selection)['exception_count'] == 1
        node._stable_variant_runtime[(candidate.track_id, candidate.variant_index)]['scored_candidate'] = candidate
        code = 'NEAR_FIELD_MOVEIT_CHECK_INCOMPLETE'
        report, _, _ = node._build_streaming_gate_audit_report(
            prepared, selection, local_funnel, code, base_report={'summary': {}, 'rows': []})
        row = report['stable_evaluations'][0]
        assert row['moveit'] is None and row['final_score'] is None and not row['selected']
        assert row['moveit_check_diagnostic']['exception_type'] == 'builtins.ValueError'
        assert row['lineage_binding']['evaluation_request_id'] == prepared.ticket.request_id
        assert row['lineage_binding']['evaluation_snapshot_stamp_sec'] == prepared.ticket.snapshot_stamp_sec
        assert row['tracking']['track_id'] == candidate.track_id
        assert row['variant_index'] == candidate.variant_index
        assert report['moveit_selection']['check_accounting'] == moveit_check_accounting(selection)
        assert json.loads(json.dumps(report))['stable_evaluations'][0]['moveit_check_diagnostic']['message'] == (
            'compressed contact evidence wire payload is oversized')

        published = []
        node._publish_preview_plan = lambda rich, legacy, **kw: published.append((rich, legacy, kw))
        node._execution_plan_validity_now_sec = lambda: 10.1
        reason = moveit_check_failure_summary(selection)
        node._publish_direct_near_field_terminal(prepared, code, reason)
        terminal, legacy, binding = published[0]
        assert not terminal.valid and not legacy.poses
        assert binding['ticket'] is prepared.ticket
        task = task_fixture.grasp_task_node
        consumer = task.GraspTaskNode.__new__(task.GraspTaskNode)
        consumer.latest_grasp6d_preview_plan = terminal
        consumer._grasp6d_plan_lock = threading.RLock()
        bound = task_fixture.GraspTaskSequenceTest()._rich_plan(plan_id='bound', stamp_sec=9.)
        bound.diagnostic = task._FAR_FIELD_OBSERVATION_PLAN
        monkeypatch.setattr(task.rospy.Time, 'now', staticmethod(lambda: task.rospy.Time.from_sec(10.2)))
        result, selected = consumer._copy_near_field_preview_candidate(bound, int(10. * 1e9),
            {'near_field_strategy': 'single_snapshot_direct', 'plan_validity_sec': 5.})
        assert selected is None and not result.ok
        assert result.code == code and result.reason == reason
        assert 'builtins.ValueError' in result.reason
        consumer.active = True
        consumer._near_field_phase_started_sec = 9.5
        consumer._near_field_phase_deadline_sec = 40.
        states, stream_calls = [], []
        consumer.set_state = lambda stage, message='', *a, **kw: states.append((stage, message))
        consumer._set_near_field_preview_stream = lambda cfg, enabled: (
            stream_calls.append(enabled) or True)
        consumer._copy_near_field_preview_candidate = lambda *a, **kw: (result, None)
        monkeypatch.setattr(task.rospy, 'sleep', lambda *a: pytest.fail(
            'a source-checked incomplete terminal must not wait out the deadline'))
        assert consumer._maybe_rebind_near_field_grasp6d_plan(
            {'near_field_strategy': 'single_snapshot_direct', 'near_field_replan_enabled': True,
             'near_field_replan_required': True, 'near_field_replan_timeout_sec': 30.}, {}, bound) is None
        assert stream_calls == [True, False]
        assert states[-1] == (task.GraspStages.FAILED, code + ': ' + reason)
    finally:
        node.shutdown_streaming_worker()


@pytest.mark.parametrize('fault', [
    'exception_count', 'invalid_result_count', 'incomplete_result_count',
    'unchecked_count', 'null_accounting', 'legacy_error'])
def test_checker_failure_cannot_become_completed_observation_recovery_proof(configured, fault):
    code = 'NEAR_FIELD_NO_REACHABLE_CANDIDATE'
    node, prepared, _ = silhouette_request(configured, code)
    assert node._observe_return_completed_contact_failure(prepared, code) is not None
    report = node._active_gate_audit_report
    counts = dict(attempted_count=3, completed_count=3, exception_count=0,
                  invalid_result_count=0, incomplete_result_count=0, unchecked_count=0)
    if fault == 'legacy_error':
        report['pipeline_funnel']['rejection_counts'] = {'MOVEIT_CHECK_ERROR': 1}
    elif fault == 'null_accounting':
        report['moveit_selection']['check_accounting'] = None
    else:
        counts[fault] = 1
        if fault != 'unchecked_count':
            counts['completed_count'] = 2
        report['moveit_selection']['check_accounting'] = counts
    assert node._observe_return_completed_contact_failure(prepared, code) is None
    assert node._observe_return_silhouette_failure(prepared, code) is None
    assert node._observe_return_phase == 'initial_contact'
