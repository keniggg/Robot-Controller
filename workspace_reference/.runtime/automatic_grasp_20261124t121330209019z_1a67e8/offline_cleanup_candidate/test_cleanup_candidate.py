#!/usr/bin/env python3
"""Exercise the original and candidate methods without importing ROS."""
import ast
import math
import sys
import unittest
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
SOURCE = ROOT / '.worktrees/protocol-v3-upgrade/src/alicia_flexible_grasp_supervisor/scripts/motion_gateway_node.py'
CANDIDATE = HERE / 'motion_gateway_node.py'
NAMES = tuple(f'Joint{i}' for i in range(1, 7))
QUANTUM = 2 * math.pi / 4096
WORDS = (795, 2201, 1912, 2027, 1787, 2077)
TARGET = tuple((word - 2048) * QUANTUM for word in WORDS)
ZERO = (0.,) * 6
HOLD = '_physical_reference_transaction_hold'
METHODS = (HOLD, '_stationary_controller_reference', '_sdk_arm_words',
           '_controller_feedback_hold_trajectory')


class GuardError(Exception):
    pass


class TestClock:
    def __init__(self, timeout, duration):
        self.elapsed = 0.
        self.params = dict(strict_execution_controller_sync_timeout_sec=timeout,
                           strict_execution_controller_sync_duration_sec=duration)

    def monotonic(self):
        return self.elapsed

    def get_time(self):
        return 100. + self.elapsed

    def sleep(self, duration):
        self.elapsed += duration

    def get_param(self, name, default):
        return self.params if name == '/robot' else default


class TestStamp:
    def __init__(self, sec):
        self.sec = sec

    def to_sec(self):
        return self.sec

    def __eq__(self, other):
        return isinstance(other, TestStamp) and self.sec == other.sec


def selected_methods(path):
    tree = ast.parse(path.read_bytes(), filename=str(path))
    owner = next(node for node in tree.body if isinstance(node, ast.ClassDef)
                 and node.name == 'MotionGateway')
    return {node.name: node for node in owner.body
            if isinstance(node, ast.FunctionDef) and node.name in METHODS}


def test_gateway(path, clock):
    methods = selected_methods(path)
    assert set(methods) == set(METHODS)
    supports = SimpleNamespace(
        get_time=clock.get_time, get_param=clock.get_param, sleep=clock.sleep,
        is_shutdown=lambda: False, Time=TestStamp,
        Duration=SimpleNamespace(from_sec=lambda sec: sec))
    node = ast.ClassDef(name='GatewayMethods', bases=[], keywords=[],
                        body=list(methods.values()), decorator_list=[])
    isolated_module = ast.fix_missing_locations(ast.Module(body=[node], type_ignores=[]))
    namespace = dict(math=math, time=clock, rospy=supports, deepcopy=deepcopy,
                     SimpleNamespace=SimpleNamespace, ObservationPathError=GuardError,
                     JointTrajectory=lambda: SimpleNamespace(header=SimpleNamespace()),
                     JointTrajectoryPoint=SimpleNamespace, ARM_NAMES=NAMES)
    exec(compile(isolated_module, str(path), 'exec'), namespace)
    return namespace['GatewayMethods']()


class Fixture:
    def __init__(self, path=CANDIDATE, *, names=NAMES, delta=0., manual=True,
                 native_watchdog=False, feedback_failure=None, early_failure=None,
                 delayed_failure=None, slow_stamp=False, timeout=2., duration=.30,
                 local_deadline=10., connections=1, first_nonzero=False):
        self.clock = TestClock(timeout, duration)
        self.gateway = test_gateway(path, self.clock)
        self.duration, self.names = duration, names
        self.target = tuple(dict(zip(NAMES, TARGET))[name] for name in names)
        self.initial = (self.target[0] + delta,) + self.target[1:]
        self.manual = manual
        self.native_watchdog = native_watchdog
        self.feedback_failure = feedback_failure
        self.early_failure = early_failure
        self.delayed_failure = delayed_failure
        self.slow_stamp = slow_stamp
        self.first_nonzero = first_nonzero
        self.log = []
        self.publications = []
        self.published_at = None
        self.phase = 5
        self.lease = SimpleNamespace(model=SimpleNamespace(epoch_ns=1),
                                     local_deadline=local_deadline,
                                     check_deadline=self.check_deadline,
                                     manual_cleanup_query=self.typed_manual_query,
                                     query=self.typed_auto_query)
        self.gateway.joint_names = names + ('right_finger',)
        self.gateway._physical_reference_lease = self.lease
        self.gateway._control_reference_epoch_ns = 1
        self.gateway._manual_control_active = self.manual_control_active
        self.gateway._fresh_accepted_reference = self.fresh_feedback
        self.gateway.trajectory_command_pub = SimpleNamespace(
            get_num_connections=lambda: connections, publish=self.publish)
        self.read_desired = self.gateway._stationary_controller_reference
        self.gateway._stationary_controller_reference = self.update_controller_reference

    def failure(self):
        return (self.delayed_failure if self.clock.elapsed >= .10 else None) or self.early_failure

    def manual_control_active(self):
        self.log.append(('manual', self.clock.elapsed))
        if self.failure() == 'epoch':
            self.gateway._control_reference_epoch_ns = 2
        return not self.manual if self.failure() == 'owner' else self.manual

    def context(self):
        self.log.append(('context', self.clock.elapsed))
        if self.failure() == 'context':
            raise GuardError('context rejected')

    def fresh_feedback(self):
        self.log.append(('feedback', self.clock.elapsed))
        if ((self.feedback_failure == 'early') or
                (self.feedback_failure == 'delayed' and self.clock.elapsed >= .10)):
            raise GuardError('accepted feedback expired')

    def check_deadline(self):
        self.log.append(('nonmanual_deadline', self.clock.elapsed))

    def current_controller(self):
        elapsed = self.clock.elapsed
        positions, velocity, acceleration = self.initial, ZERO, ZERO
        if self.published_at is not None:
            positions = self.target
            if elapsed - self.published_at < self.duration:
                velocity, acceleration = (1e-21,) + ZERO[1:], (1e-16,) + ZERO[1:]
        elif self.first_nonzero or self.failure() == 'controller_derivatives':
            velocity = (1e-21,) + ZERO[1:]
        if self.failure() == 'controller':
            positions = (positions[0] + QUANTUM,) + positions[1:]
        stamp = 100. + (elapsed * .1 if self.slow_stamp else elapsed)
        return SimpleNamespace(header=SimpleNamespace(stamp=TestStamp(stamp)),
                               joint_names=self.names,
                               desired=SimpleNamespace(positions=positions,
                                                       velocities=velocity,
                                                       accelerations=acceleration))

    def update_controller_reference(self, names, require_stationary=True):
        self.log.append(('controller', require_stationary, self.clock.elapsed))
        self.gateway._trajectory_controller_state = self.current_controller()
        return self.read_desired(names, require_stationary=require_stationary)

    def typed_states(self, require_stationary):
        failure = self.failure()
        words = WORDS if failure != 'words' else (WORDS[0] + 1,) + WORDS[1:]
        desired = self.current_controller().desired
        stationary = not any(desired.velocities + desired.accelerations)
        if self.native_watchdog and self.published_at is not None and not stationary:
            self.phase = 6
        return (SimpleNamespace(output_gated=failure != 'gate', sdk_counts=words,
                                pending_complete=failure != 'pending', stationary=stationary),) * 2

    def typed_manual_query(self, *, phases, require_stationary):
        self.log.append(('manual_query', phases, require_stationary, self.clock.elapsed))
        result = self.typed_states(require_stationary)
        if self.phase not in phases or self.failure() == 'typed_evidence':
            raise GuardError('PHYSICAL_MANUAL_CLEANUP_EVIDENCE_REQUIRED')
        return result

    def typed_auto_query(self, *, phases, armed):
        self.log.append(('auto_query', phases, armed, self.clock.elapsed))
        return self.typed_states(False)

    def publish(self, message):
        self.log.append(('publish', self.clock.elapsed))
        self.published_at = self.clock.elapsed
        self.publications.append(message)

    def run(self):
        method = getattr(self.gateway, HOLD)
        return method(self.lease, self.target, WORDS, 5, manual_cleanup=self.manual,
                      context_validator=self.context)


class CleanupCandidateTests(unittest.TestCase):
    def test_only_the_transaction_method_has_changed(self):
        before = SOURCE.read_bytes().splitlines(keepends=True)
        after = CANDIDATE.read_bytes().splitlines(keepends=True)
        original = selected_methods(SOURCE)[HOLD]
        candidate = selected_methods(CANDIDATE)[HOLD]
        self.assertEqual(before[:original.lineno - 1], after[:candidate.lineno - 1])
        self.assertEqual(before[original.end_lineno:], after[candidate.end_lineno:])

    def test_original_republishing_can_latch_native_phase5_fault(self):
        fixture = Fixture(SOURCE, delta=5e-15, native_watchdog=True)
        with self.assertRaisesRegex(GuardError, 'CLEANUP_EVIDENCE_REQUIRED'):
            fixture.run()
        self.assertEqual(fixture.phase, 6)
        self.assertEqual(len(fixture.publications), 1)

    def test_matching_fp_offset_waits_for_fresh_stationary_reference_without_publishing(self):
        fixture = Fixture(delta=5e-15, native_watchdog=True)
        result = fixture.run()
        self.assertAlmostEqual(result.positions[0], TARGET[0], delta=1e-12)
        self.assertGreater(result.controller_stamp_sec, 100. + fixture.duration)
        self.assertEqual(result.velocities + result.accelerations, list(ZERO + ZERO))
        self.assertEqual(fixture.publications, [])
        self.assertTrue(all(event[2] for event in fixture.log if event[0] == 'manual_query'))

    def test_joint_name_reordering_still_compares_sdk_words_in_canonical_order(self):
        fixture = Fixture(names=NAMES[::-1], delta=5e-15)
        fixture.run()
        self.assertEqual(fixture.publications, [])

    def test_reference_differences_follow_the_existing_publish_path(self):
        for delta in (1e-10, 3 * QUANTUM):
            with self.subTest(delta=delta):
                original, candidate = Fixture(SOURCE, delta=delta), Fixture(delta=delta)
                self.assertEqual(original.run(), candidate.run())
                self.assertEqual(len(candidate.publications), 1)
                self.assertEqual(
                    candidate.publications[0].points[0].positions, list(TARGET))
                self.assertEqual(candidate.publications[0].points[0].time_from_start, .30)
                rejected = Fixture(delta=delta, native_watchdog=True)
                with self.assertRaisesRegex(GuardError, 'CLEANUP_EVIDENCE_REQUIRED'):
                    rejected.run()
                self.assertEqual(len(rejected.publications), 1)

    def test_nonzero_controller_derivatives_do_not_select_noop(self):
        fixture = Fixture(first_nonzero=True)
        with self.assertRaisesRegex(GuardError, 'GATE_OR_WIRE_CHANGED'):
            fixture.run()
        self.assertEqual(fixture.publications, [])

    def test_nonzero_derivative_in_noop_probe_falls_back_to_original_path(self):
        fixture = Fixture(native_watchdog=True)
        read_controller = fixture.gateway._stationary_controller_reference

        def read_with_transient(names, require_stationary=True):
            fixture.first_nonzero = True
            try:
                return read_controller(names, require_stationary=require_stationary)
            finally:
                fixture.first_nonzero = False

        fixture.gateway._stationary_controller_reference = read_with_transient
        with self.assertRaisesRegex(GuardError, 'CLEANUP_EVIDENCE_REQUIRED'):
            fixture.run()
        self.assertEqual(len(fixture.publications), 1)

    def test_noop_not_selected_when_controller_words_fail_exact_comparison(self):
        fixture = Fixture(delta=5e-15, native_watchdog=True)
        fixture.gateway._sdk_arm_words = lambda _: (WORDS[0] + 1,) + WORDS[1:]
        with self.assertRaisesRegex(GuardError, 'CLEANUP_EVIDENCE_REQUIRED'):
            fixture.run()
        self.assertEqual(len(fixture.publications), 1)

    def test_invalid_initial_live_guards_do_not_publish(self):
        for fault in ('owner', 'epoch', 'context', 'words', 'gate', 'pending', 'typed_evidence'):
            with self.subTest(fault=fault):
                fixture = Fixture(early_failure=fault)
                with self.assertRaises(GuardError):
                    fixture.run()
                self.assertEqual(fixture.publications, [])
        for feedback_failure in ('early', 'delayed'):
            with self.subTest(feedback_failure=feedback_failure):
                fixture = Fixture(feedback_failure=feedback_failure)
                with self.assertRaisesRegex(GuardError, 'accepted feedback expired'):
                    fixture.run()
                self.assertEqual(fixture.publications, [])

    def test_noop_stops_if_source_or_controller_changes_during_wait(self):
        for fault in ('owner', 'epoch', 'context', 'words', 'gate', 'pending',
                      'typed_evidence', 'controller', 'controller_derivatives'):
            with self.subTest(fault=fault):
                fixture = Fixture(delayed_failure=fault)
                with self.assertRaises(GuardError):
                    fixture.run()
                self.assertEqual(fixture.publications, [])

    def test_noop_needs_controller_stamp_past_original_duration_within_timeout(self):
        fixture = Fixture(timeout=.40, slow_stamp=True)
        with self.assertRaisesRegex(GuardError, 'HOLD_NOT_CONFIRMED'):
            fixture.run()
        self.assertEqual(fixture.publications, [])
        self.assertGreaterEqual(fixture.clock.elapsed, .40)
        self.assertLess(fixture.clock.elapsed, .42)

    def test_existing_transport_and_timing_guards_still_apply(self):
        for options, message in (({'connections': 0}, 'TRANSPORT_MISSING'),
                                 ({'duration': .01}, 'TIMING_INVALID')):
            with self.subTest(options=options):
                fixture = Fixture(**options)
                with self.assertRaisesRegex(GuardError, message):
                    fixture.run()
                self.assertEqual(fixture.publications, [])

    def test_nonmanual_trace_and_lease_deadline_equal_original(self):
        for deadline in (4., .15):
            with self.subTest(deadline=deadline):
                original = Fixture(SOURCE, manual=False, local_deadline=deadline)
                candidate = Fixture(manual=False, local_deadline=deadline)
                if deadline < .30:
                    for fixture in (original, candidate):
                        with self.assertRaisesRegex(GuardError, 'HOLD_NOT_CONFIRMED'):
                            fixture.run()
                else:
                    self.assertEqual(original.run(), candidate.run())
                self.assertEqual(original.log, candidate.log)
                self.assertEqual(original.publications, candidate.publications)


if __name__ == '__main__':
    unittest.main(verbosity=2)
