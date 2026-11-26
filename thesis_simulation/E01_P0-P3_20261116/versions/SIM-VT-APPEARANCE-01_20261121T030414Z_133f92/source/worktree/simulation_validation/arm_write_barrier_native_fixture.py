"""Constructed typed protocol inputs through original native endpoints.

This is NOT historical raw-ARM replay, actuator confirmation, mj_step, or a
physical-task result. Synthetic accepted/CONFIRMED messages are declared input
conditions. Native evidence and ARM responses are never mocked or overwritten.
The command schedule uses the real VirtualExecution next/commit implementation;
a test-only writer emits SDK bytes using the original compiled SDK codec.
"""
from copy import deepcopy
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np

from .inprocess_transport import InProcessTransport
from .test_virtual_execution import parameters
from .virtual_execution import ARM, VirtualExecution, point
from .virtual_execution_reference import serialized


class ConstructedTypedWriter:
    """Explicit synthetic transport; no real actuator or confirmation claim."""
    def __init__(self, bus, codec):
        from sensor_msgs.msg import JointState
        self.bus, self.quantize_command = bus, codec
        self.acquired = True
        self.last_committed_stamp = 9_990_000_000
        self.last_command_step = 5
        self.admitted_command = None
        self.commits = []
        with bus.node('/alicia_d_driver_node'):
            self.command_pub = bus.publisher('/alicia_d/sdk_command', JointState)
            self.reference_pub = bus.publisher('/alicia_d/control_reference', JointState)

    def admit_command(self, requested, stamp):
        self.admitted_command = (np.array(requested, copy=True), stamp)
        return True  # Synthetic writer admission, never a native evidence override.

    def commit_command(self, actual, stamp, step, *, motion):
        from sensor_msgs.msg import JointState
        assert self.admitted_command is not None
        requested, admitted_stamp = self.admitted_command
        expected, words = self.quantize_command(requested)
        assert admitted_stamp == stamp and np.array_equal(actual, expected)
        assert stamp > self.last_committed_stamp and step > self.last_command_step
        msg = JointState()
        msg.header.stamp = self.bus.rospy.Time(stamp // 10**9, stamp % 10**9)
        msg.header.frame_id = 'sdk_transmitted'
        msg.name, msg.position = list(ARM), actual[:6].tolist()
        self.command_pub.publish(msg)
        msg.header.frame_id = 'sdk_tracking'
        msg.name += ['right_finger']
        msg.position += [float(actual[7]-actual[6])]
        self.reference_pub.publish(msg)
        self.last_committed_stamp, self.last_command_step = stamp, step
        self.admitted_command = None
        self.commits.append(dict(stamp_ns=stamp, next_step=step,
            words=words.tolist(), motion=motion))


class NativeArmCase:
    """Fresh native endpoint pair for one finite, source-time schedule."""
    def __init__(self, output, codec):
        from test_r22_typed_client_independent import case
        from alicia_flexible_grasp.robot.physical_reference_client import PhysicalReferenceLease
        from alicia_d_driver.srv import SetPhysicalReference, SetPhysicalReferenceRequest
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Header, String
        from control_msgs.msg import JointTrajectoryControllerState
        from actionlib_msgs.msg import GoalStatusArray
        self.output = Path(output)
        self.output.mkdir()
        synthetic = case()  # Real immutable contract; its Mock peers are NOT used.
        self.contract, self.envelope = synthetic.contract, synthetic.envelope
        self.bus = InProcessTransport(parameters(), self.contract.following_model.epoch_ns).install()
        self.execution = None
        try:
            self.writer = ConstructedTypedWriter(self.bus, codec)
            initial, _ = codec([0.]*6+[-.025, .025])
            self.execution = VirtualExecution(self.bus, parameters(), self.output/'execution',
                self.writer, initial, .002)
            self.calls = []
            self.on_driver_query = None
            with self.bus.node('/alicia_d_driver_node'):
                self.encoder = self.bus.publisher('/alicia_d/accepted_joint_states', JointState)
                self.epoch_pub = self.bus.publisher('/alicia_d/control_reference_epoch', Header)
                self.status_pub = self.bus.publisher('/alicia_d/actuation_status', String)
            with self.bus.node('/bessica_d_hw_interface'):
                self.controller = self.bus.publisher('/alicia_controller/state', JointTrajectoryControllerState)
                self.actions = self.bus.publisher('/alicia_controller/follow_joint_trajectory/status', GoalStatusArray)
            epoch = Header(); epoch.stamp = self.stamp(self.contract.following_model.epoch_ns)
            self.epoch_pub.publish(epoch)
            self.status_pub.publish(String(data='CONFIRMED:explicit-constructed-protocol-input'))
            self.execution.reference.environment(True, 9_990_000_000, initial, initial, np.zeros(8))
            # Five stationary SDK/encoder inputs spanning more than the original 300 ms.
            for sdk_ns in (9_590_000_000, 9_690_000_000, 9_790_000_000, 9_890_000_000, 9_990_000_000):
                self.bus.advance(sdk_ns+1_000_000, run_timers=False)
                sdk = JointState(); sdk.header.stamp = self.stamp(sdk_ns)
                sdk.header.frame_id = 'sdk_transmitted'; sdk.name = list(ARM)
                sdk.position = list(self.contract.following_model.source_sdk_positions_rad)
                self.writer.command_pub.publish(sdk)
                enc = deepcopy(sdk); enc.header.stamp = self.stamp(sdk_ns+1_000_000)
                enc.header.frame_id = 'sdk_measured'
                enc.name += ['right_finger']
                enc.position = list(self.contract.following_model.source_accepted_positions_rad)+[.05]
                enc.velocity = [0.]*7
                self.encoder.publish(enc)
                self.publish_controller(sdk_ns+1_000_000)
                idle = GoalStatusArray(); idle.header.stamp = self.stamp(sdk_ns+1_000_000)
                self.actions.publish(idle)
                self.bus.drain()
            self.bus.advance(10_000_000_000, run_timers=False)
            paths = ('/alicia_d/physical_reference', '/bessica_d_hw_interface/physical_reference')
            proxies = [self.bus.rospy.ServiceProxy(p, SetPhysicalReference) for p in paths]
            def call(index, request):
                before = serialized(request)
                with self.bus.node('/motion_gateway'):
                    response = proxies[index](request)
                self.calls.append(dict(endpoint=('driver', 'hardware')[index],
                    operation=request.operation, request=before, response=serialized(response),
                    success=response.success, code=response.code, state=deepcopy(response.state)))
                if index == 0 and request.operation == request.QUERY and self.on_driver_query:
                    callback, self.on_driver_query = self.on_driver_query, None
                    callback()
                return response
            source = dict(model_sha256=self.contract.following_model.model_sha256,
                epoch_ns=self.contract.following_model.epoch_ns, joint_names=list(ARM),
                sdk_stamp_ns=9_990_000_000, accepted_stamp_ns=9_991_000_000,
                sdk_positions_rad=list(self.contract.following_model.source_sdk_positions_rad),
                accepted_positions_rad=list(self.contract.following_model.source_accepted_positions_rad))
            self.lease = PhysicalReferenceLease(self.contract, request_factory=SetPhysicalReferenceRequest,
                driver_call=lambda r: call(0, r), hardware_call=lambda r: call(1, r),
                owner_token='constructed-owner', goal_token='constructed-goal', selection_generation=1,
                issued_ns=9_999_000_000, deadline_ns=30_000_000_000, maximum_duration_sec=20.,
                fresh_sample=source, controller_stamp_ns=9_991_000_000,
                episode_id='constructed-arm-schedule', episode_deadline_ns=25_000_000_000,
                episode_duration_sec=8., clock=self.execution.reference.clock_sample,
                ros_now_ns=lambda: self.bus.now_ns)
            self.node = NS(_physical_reference_lease=self.lease,
                _control_reference_epoch_ns=self.lease.model.epoch_ns)
            self.execution.speed_profiles = NS(gateway=self.node)
            self.lease.prepare()
            self.bus.advance(10_002_000_000, run_timers=False)
            self.publish_controller(self.bus.now_ns)
            self.bus.drain()
            self.lease.commit()
            self.execution.desired = point(self.contract.physical_reference[0])
            self.execution.write_stamp = self.writer.last_committed_stamp
            self.execution.last_transmit = self.execution.write_stamp
            self.execution.write_step = self.writer.last_command_step
            self.calls.clear()
        except BaseException:
            self.close()
            raise

    def stamp(self, ns):
        return self.bus.rospy.Time(ns // 10**9, ns % 10**9)

    def publish_controller(self, ns):
        from control_msgs.msg import JointTrajectoryControllerState
        msg = JointTrajectoryControllerState(); msg.header.stamp = self.stamp(ns)
        msg.joint_names = list(ARM)
        msg.desired = point(self.contract.physical_reference[0])
        msg.actual = point(self.contract.following_model.source_accepted_positions_rad)
        msg.error = point([0.]*6)
        self.controller.publish(msg)

    def prepare_keepalive(self):
        # Advance only the synthetic transport schedule. No mj_step is claimed.
        self.bus.advance(10_090_000_000, run_timers=False)
        self.sim_time = (self.bus.now_ns-self.execution.epoch)*1e-9
        self.next_target = self.execution.next_command(self.sim_time, 5)
        assert self.execution.pending['transmit']
        assert np.array_equal(self.next_target, self.execution.written)
        return self.next_target

    def commit_keepalive(self):
        self.execution.commit_written(self.next_target, self.sim_time, 5)

    def enable_candidate(self):
        from .arm_write_barrier_candidate import ArmWriteBarrier
        output = self.output/'candidate'; output.mkdir()
        self.manager = ArmWriteBarrier(self.execution, self.node, output)
        self.execution.arm_write_barrier_candidate = True
        self.execution.arm_write_barrier = self.manager
        return self.manager

    def native_summary(self):
        return dict(scope='constructed typed/native scheduling only', mj_steps=0,
            historical_raw_arm_replay=False, physics_passed=False,
            calls=[dict(endpoint=r['endpoint'], operation=r['operation'], success=r['success'],
                code=r['code'], pending_complete=r['state'].pending_complete,
                sdk_stamp_ns=r['state'].sdk_stamp_ns,
                request_sha256=hashlib.sha256(r['request']).hexdigest(),
                response_sha256=hashlib.sha256(r['response']).hexdigest()) for r in self.calls])

    def save(self, outcome, **extra):
        """Persist the original typed bytes, plus explicit scope of this fixture."""
        records = self.output/'typed_records'
        records.mkdir()
        for i, row in enumerate(self.calls):
            for kind in ('request', 'response'):
                (records/('%03d_%s.bin' % (i, kind))).write_bytes(row[kind])
        report = self.native_summary()
        report.update(outcome=outcome, **extra)
        report['publications'] = list(self.bus.publications)
        report['writer_commits'] = self.writer.commits
        report['source_configuration'] = json.loads(
            (self.output/'execution/physical_reference/configuration.json').read_text()) if (
            self.output/'execution/physical_reference/configuration.json').exists() else None
        (self.output/'results.json').write_text(json.dumps(report, indent=2, sort_keys=True)+'\n')
        return report

    def close(self):
        try:
            if self.execution is not None:self.execution.close(restore=True)
        finally:
            self.bus.close()
