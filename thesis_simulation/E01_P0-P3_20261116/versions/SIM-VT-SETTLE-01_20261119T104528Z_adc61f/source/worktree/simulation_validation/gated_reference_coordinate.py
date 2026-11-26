"""Controller-coordinate interpolation while original output writers gate.

This is not an actuator trajectory. The original transaction supplies its exact
target and both original C++ endpoints must keep the last SDK command held.
Physical curves continue through SourceSpline and the unchanged speed limits.
"""
from copy import deepcopy
import math
import numpy as np

from .trajectory_component import ARM, SourceSpline, hold_point


class GatedReferenceCoordinate:
    sample = SourceSpline.sample

    @classmethod
    def prepare(cls, execution, message):
        from alicia_flexible_grasp.robot.physical_reference_client import PhysicalReferenceLease
        provider = execution.speed_profiles
        gateway = getattr(provider, 'gateway', None)
        lease = getattr(gateway, '_physical_reference_lease', None)
        states = execution.reference.snapshot_states()
        phases = (PhysicalReferenceLease.PREPARED, PhysicalReferenceLease.RELEASE_PENDING)
        if not any(s.phase in phases for s in states):
            return None
        if type(lease) is not PhysicalReferenceLease:
            raise ValueError('gated coordinate transaction requires original lease')
        result = cls()
        result.lease = lease; result.gateway = gateway
        result.phase = states[0].phase
        result.written = execution.written.copy()
        result.validate_live(execution, states, stationary=True)
        if (execution.active is not None or tuple(message.joint_names) != ARM
                or message.header.frame_id not in ('', 'base_link')
                or message.header.stamp.to_nsec() != 0 or len(message.points) != 1):
            raise ValueError('gated coordinate transaction shape rejected')
        end = message.points[0]
        result.duration = end.time_from_start.to_sec()
        cfg = execution.parameters.get('/robot', {})
        def original_parameter(name, default):
            return float(execution.parameters.get('/robot/'+name, cfg.get(name, default)))
        duration = original_parameter('strict_execution_controller_sync_duration_sec', .30)
        timeout = original_parameter('strict_execution_controller_sync_timeout_sec', 2.)
        if not (math.isfinite(duration) and math.isfinite(timeout)
                and .05 <= duration < timeout <= 3.
                and end.time_from_start.to_nsec() == execution.bus.rospy.Duration.from_sec(duration).to_nsec()):
            raise ValueError('gated coordinate original timing differs')
        if result.phase == lease.PREPARED:
            initial = lease.contract.wire_reference[0]
            target = lease.contract.physical_reference[0]
            if tuple(execution.desired.positions) != tuple(initial):
                raise ValueError('gated coordinate checked initial reference differs')
        else:
            from alicia_flexible_grasp.robot.stationary_following import SDK_QUANTUM_RAD
            target = tuple((c-2048)*SDK_QUANTUM_RAD for c in lease.release_counts)
        if tuple(end.positions) != tuple(target):
            raise ValueError('gated coordinate source target differs')
        for p in (execution.desired, end):
            if (len(p.positions) != 6 or not np.isfinite(p.positions).all()
                    or tuple(p.velocities) != (0.,)*6 or tuple(p.accelerations) != (0.,)*6
                    or getattr(p, 'effort', ())):
                raise ValueError('gated coordinate requires finite stopped endpoints')
            if (np.any(np.array(p.positions) < execution.arm_limits[:, 0])
                    or np.any(np.array(p.positions) > execution.arm_limits[:, 1])):
                raise ValueError('gated coordinate original joint range rejected')
        from moveit_msgs.msg import RobotTrajectory
        from alicia_flexible_grasp.robot.observation_path_guard import segment_coefficients
        # Certify the actual retained actuator curve under unchanged limits.
        held = RobotTrajectory(); held.joint_trajectory.joint_names = list(ARM)
        a = hold_point(result.written[:6]); b = deepcopy(a)
        b.time_from_start = deepcopy(end.time_from_start)
        held.joint_trajectory.points = [a, b]
        result.velocity_audit = SourceSpline(held, a, execution.speed).velocity_audit
        result.initial = np.asarray(execution.desired.positions, float).copy()
        result.final = np.asarray(end.positions, float).copy()
        result.segments = [(0., result.duration,
            segment_coefficients(execution.desired, end, result.duration, 6))]
        result.segment_ends = (result.duration,)
        return result

    def validate_live(self, execution, states=None, *, stationary=False):
        from alicia_flexible_grasp.robot.endpoint_correction import sdk_counts
        lease = self.lease
        if (getattr(self.gateway, '_physical_reference_lease', None) is not lease
                or execution.manual
                or getattr(self.gateway, '_control_reference_epoch_ns', None) != lease.model.epoch_ns):
            raise ValueError('gated coordinate source owner changed')
        lease.check_deadline()
        states = execution.reference.snapshot_states() if states is None else states
        counts = (lease.template.baseline_sdk_counts if self.phase == lease.PREPARED
                  else lease.release_counts)
        if counts is None or len(states) != 2:
            raise ValueError('gated coordinate two original endpoint states required')
        for state in states:
            if (state.phase != self.phase or self.phase not in (lease.PREPARED, lease.RELEASE_PENDING)
                    or not state.output_gated or not state.evidence_valid or not state.pending_complete
                    or (stationary and not state.stationary)
                    or not 0 <= execution.bus.now_ns-state.header.stamp.to_nsec() <= 500000000
                    or tuple(state.sdk_counts) != tuple(counts)
                    or tuple(state.bias_rad) != tuple(lease.model.bias_rad)):
                raise ValueError('gated coordinate original endpoint evidence rejected')
            for field in ('binding_id', 'owner_token', 'epoch_ns', 'selection_generation',
                    'plan_sha256', 'model_sha256', 'deadline_ns', 'episode_id',
                    'episode_deadline_ns', 'previous_binding_id'):
                if getattr(state, field) != getattr(lease.template, field):
                    raise ValueError('gated coordinate original binding changed: '+field)
        if (not np.array_equal(execution.written, self.written)
                or tuple(sdk_counts(execution.written[:6])) != tuple(counts)):
            raise ValueError('gated coordinate retained actuator words changed')

    def check_step(self, execution, elapsed):
        axes = slice(None) if elapsed < self.duration else slice(0, 6)
        if not np.array_equal(execution.written[axes], self.written[axes]):
            raise ValueError('gated coordinate actual held command changed')
        if elapsed < self.duration:
            self.validate_live(execution)

    def check_mapping(self, execution, elapsed, wire):
        from alicia_flexible_grasp.robot.endpoint_correction import sdk_counts
        if wire is not None:
            if elapsed < self.duration:
                raise ValueError('gated coordinate output opened before completion')
            if not np.array_equal(sdk_counts(wire), sdk_counts(self.written[:6])):
                raise ValueError('gated coordinate completed mapping changes retained words')
