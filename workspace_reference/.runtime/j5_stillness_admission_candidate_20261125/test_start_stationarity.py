"""ROS-free tests of the isolated GraspTaskNode.start_cb implementation."""
from collections import deque
from contextlib import contextmanager
import importlib.util
import json
import math
from pathlib import Path
import threading
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from sensor_msgs.msg import JointState
import yaml

STAGE = Path(__file__).resolve().parent
ROOT = STAGE.parents[1]
PRODUCTION = ROOT / '.worktrees/protocol-v3-upgrade/src/alicia_flexible_grasp_supervisor'
LOGS = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/grasp_records')
RAW_MANUAL = ROOT / '.runtime/j5_manual_hold_recurrence_20261125t082000z/passive_sample.json'

spec = importlib.util.spec_from_file_location('isolated_grasp_task', STAGE / 'grasp_task_node.py')
task = importlib.util.module_from_spec(spec)
spec.loader.exec_module(task)
POLICY = yaml.safe_load((PRODUCTION / 'config/grasp_params.yaml').read_text())['grasp']
QUANTUM = 2 * math.pi / 4096


def measured(stamp, words=None):
    row = JointState()
    row.header.stamp = task.rospy.Time(stamp // 1_000_000_000, stamp % 1_000_000_000)
    row.header.frame_id = 'sdk_measured'
    row.name = list(task.ARM_NAMES) + ['right_finger']
    row.position = [(w - 2048) * QUANTUM for w in (words or [2048] * 6)] + [.05]
    return row


def synthetic_still():
    return [measured(10_000_000_000 + i * 100_000_000) for i in range(10)]


@pytest.fixture
def start_node(monkeypatch):
    assert Path(task.__file__).resolve() == STAGE / 'grasp_task_node.py'

    def forbidden(*args, **kwargs):
        pytest.fail('attempted to use a ROS node, service, or topic in an offline fixture')

    for name in ('init_node', 'Publisher', 'Subscriber', 'Service', 'ServiceProxy'):
        monkeypatch.setattr(task.rospy, name, forbidden)
    monkeypatch.setattr(task.rospy, 'logerr_throttle', Mock())

    def create(rows, *, epoch=9_000_000_000, now_ns=None, manual=False,
               pending=False, confirmation=True, rich=True, values=None):
        stamp = (rows[-1].header.stamp.to_nsec() if rows else 11_000_000_000)
        now = measured(stamp + 1_000_000 if now_ns is None else now_ns).header.stamp
        cfg = dict(POLICY, use_grasp6d_plan=rich,
                   require_actuation_confirmation=confirmation,
                   auto_confirm_actuation_from_observation=True,
                   calibration_interlock_active=False)
        cfg.update(values or {})
        monkeypatch.setattr(task.rospy, 'get_param',
                            lambda key, default=None: {
                                '/gui/joint_direct_mode': manual, '/grasp': cfg,
                            }.get(key, default))
        monkeypatch.setattr(task.rospy.Time, 'now', lambda: now)
        node = task.GraspTaskNode.__new__(task.GraspTaskNode)
        node.active = False
        node._start_inflight = False
        node._start_lock = threading.RLock()
        node._grasp6d_plan_lock = threading.RLock()
        node._following_evidence_lock = threading.RLock()
        node._following_accepted_history = deque(rows, maxlen=128)
        node._following_epoch_ns = epoch
        # Stored /joint_states alone must never pass this check.
        node.latest_joint_state = measured(now.to_nsec())
        node.latest_actuation_status_time = now
        node.latest_actuation_status = ('PENDING:POSITIVE_ENABLE_REQUESTED' if pending
                                        else 'CONFIRMED:MEASURED_DIRECTIONAL_RESPONSE')
        order = []
        plan = SimpleNamespace(diagnostic='FAR_FIELD_OBSERVATION_PLAN')
        node._copy_requested_grasp6d_plan = Mock(side_effect=lambda *a:
            order.append('bind') or (SimpleNamespace(ok=True), plan))
        node._freeze_execution_plan = Mock(side_effect=lambda arg: order.append('freeze') or arg)
        node._start_direct_contact_budget = Mock(side_effect=lambda *a: order.append('budget'))
        node._bootstrap_bound_actuation = Mock(side_effect=lambda *a: order.append('bootstrap') or True)
        node.execute = Mock(side_effect=lambda **kw: order.append('execute') or True)
        node._set_near_field_active = Mock()
        node._clear_bound_execution_plan = Mock()
        node.set_state = Mock()
        return node, order

    return create


def start(node, execute=True):
    return node.start_cb(SimpleNamespace(execute=execute, plan_id='bound'))


def assert_refused_before_reservation(node, order, expected):
    result = start(node)
    assert not result.success
    assert expected in result.message
    assert not node.active and not node._start_inflight
    assert len(order) == 0
    node._copy_requested_grasp6d_plan.assert_not_called()
    node._freeze_execution_plan.assert_not_called()
    node._start_direct_contact_budget.assert_not_called()
    node._bootstrap_bound_actuation.assert_not_called()
    node._set_near_field_active.assert_not_called()
    node.execute.assert_not_called()
    node.set_state.assert_not_called()


@pytest.mark.parametrize('pending', [False, True])
def test_confirmed_and_bootstrap_with_fresh_stillness_use_existing_order(start_node, pending):
    node, order = start_node(synthetic_still(), pending=pending)
    assert start(node).success
    assert order == ['bind', 'freeze', 'budget'] + (['bootstrap'] if pending else []) + ['execute']
    assert not node.active and not node._start_inflight


@pytest.mark.parametrize('pending', [False, True])
def test_confirmed_and_bootstrap_with_j5_motion_reject_before_reservation(start_node, pending):
    rows = synthetic_still()
    for row in rows[1::2]:
        row.position[4] = 11 * QUANTUM
    node, order = start_node(rows, pending=pending)
    assert_refused_before_reservation(node, order, 'ACTUATION_START_NOT_STATIONARY: accepted feedback range')


@pytest.mark.parametrize('fault', ['missing', 'short', 'stale', 'old_epoch', 'duplicate',
                                   'gap', 'wrong_frame', 'invalid_policy'])
def test_source_and_policy_fail_closed(start_node, fault):
    rows = synthetic_still()
    settings = {}
    if fault == 'missing':
        rows = []
    if fault == 'short':
        rows = rows[-4:]
    if fault == 'stale':
        settings['now_ns'] = 12_000_000_000
    if fault == 'old_epoch':
        settings.update(epoch=11_000_000_000, now_ns=11_100_000_000)
    if fault == 'duplicate':
        rows[3] = rows[2]
    if fault == 'gap':
        rows = rows[:3] + rows[6:]
    if fault == 'wrong_frame':
        rows[5].header.frame_id = 'replayed_heartbeat'
    if fault == 'invalid_policy':
        settings['values'] = {'motion_settle_min_sec': float('nan')}
    node, order = start_node(rows, **settings)
    assert_refused_before_reservation(node, order, 'ACTUATION_START_NOT_STATIONARY')


def test_original_manual_gate_and_dry_run_are_unchanged(start_node):
    node, order = start_node([], manual=True, pending=True)
    assert_refused_before_reservation(node, order, 'MANUAL_CONTROL_ACTIVE')
    assert start(node, execute=False).message == 'execute=false'


def test_configuration_without_hardware_actuation_requirement_is_unchanged(start_node):
    node, order = start_node([], confirmation=False, rich=False)
    assert start(node).success
    assert order == ['budget', 'execute']


def test_hold_snapshot_is_taken_after_acquiring_plan_lock(start_node):
    rows = synthetic_still()
    node, order = start_node(rows)
    original_guard = node._grasp6d_plan_guard

    @contextmanager
    def plan_guard():
        # Model feedback arriving before the contested plan guard is granted.
        for message in rows[::2]:
            message.position[4] = 11 * QUANTUM
        with original_guard():
            yield

    node._grasp6d_plan_guard = plan_guard
    assert_refused_before_reservation(node, order, 'accepted feedback range is not stationary')


@pytest.mark.parametrize('record,stable', [
    ('20261125T052458.959668Z_92248c13c72f4bcfb8fc42e1d86504fb', False),
    ('20261125T081401.648653Z_5425fb3e127c4088800c16ef4347290f', True),
])
def test_archived_automatic_joint_windows(start_node, record, stable):
    folder = LOGS / record
    receipt = json.loads((folder / 'current_pair_attempt.json').read_bytes())
    events = [json.loads(line) for line in (folder / 'quiesce_trace.jsonl').open()]
    arrival = next(row['stamp_ns'] for row in events if row['kind'] == 'result')
    rows = [measured(row['stamp_ns'], row['words']) for row in events
            if row['kind'] == 'measured' and arrival <= row['stamp_ns'] <= arrival + 4_089_147_983]
    node, order = start_node(rows, epoch=receipt['before']['epoch_ns'])
    if stable:
        assert start(node).success
        assert order == ['bind', 'freeze', 'budget', 'execute']
    else:
        assert_refused_before_reservation(node, order, 'accepted feedback range is not stationary')


def test_latest_archived_manual_j5_alone_is_enough_to_reject(start_node):
    # The tap saved only J5. Constant values for the other axes and gripper
    # isolate a lower bound on six-axis motion rather than inventing full data.
    streams = json.loads(RAW_MANUAL.read_bytes())['received']
    encoder = streams['accepted_encoder']
    words = [row['value'] for row in encoder]
    assert words == [row['value'] for row in streams['raw_encoder']]
    assert max(words) - min(words) == 11
    epoch = streams['epoch'][-1]['value']
    rows = [measured(row['stamp_ns'], [2048] * 4 + [row['value'], 2048]) for row in encoder]
    decisions = []
    for i, row in enumerate(rows):
        if row.header.stamp.to_nsec() < rows[0].header.stamp.to_nsec() + 800_000_000:
            continue
        node, order = start_node(rows[:i + 1], epoch=epoch)
        result = start(node)
        assert not result.success and not order and not node.active and not node._start_inflight
        decisions.append(result.message)
    assert len(decisions) == 25
    assert sum('accepted feedback range is not stationary' in reason for reason in decisions) == 12
