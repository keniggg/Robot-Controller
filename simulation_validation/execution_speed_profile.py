"""Read the original active planner's exact speed proof at local publication.

No planner, gate, trajectory or parameter is changed here. This is optional
simulation transport metadata, not a production permission or a motion result.
The default contact map remains in force without an exact current source proof.
"""
from copy import deepcopy
import hashlib
import json
import math

from .trajectory_component import ARM


class GatewaySpeedProfiles:
    def __init__(self, gateway, parameters):
        self.gateway = gateway
        self.global_ceiling = float(parameters['/robot/strict_execution_max_joint_velocity_rad_s'])
        if not math.isfinite(self.global_ceiling) or self.global_ceiling <= 0.:
            raise ValueError('invalid frozen global speed ceiling')

    def capture(self, envelope, baseline):
        from moveit_msgs.msg import RobotTrajectory
        from alicia_flexible_grasp.robot.moveit_planner import MoveItPlanner
        from alicia_flexible_grasp.robot.observation_path_guard import wire_digest
        plan = RobotTrajectory()
        plan.joint_trajectory = deepcopy(envelope.goal.trajectory)
        digest = wire_digest(plan)
        result = dict(kind='unchanged_contact_default', trajectory_sha256=digest,
                      limits=dict(baseline))
        planner = getattr(self.gateway, 'planner', None)
        if planner is None:
            return result
        if type(planner) is not MoveItPlanner:
            raise ValueError('source speed provider requires original planner type')
        audit = deepcopy(getattr(planner, '_last_controller_reference_audit', None))
        cached = getattr(planner, '_last_pose_plan', None)
        proof_digest = digest
        mapped = None
        lease = getattr(self.gateway, '_physical_reference_lease', None)
        if lease is not None:
            from alicia_flexible_grasp.robot.physical_reference_client import PhysicalReferenceLease
            from alicia_flexible_grasp.robot.physical_reference_contract import (
                validate_dual_reference, message_bytes)
            if type(lease) is not PhysicalReferenceLease:
                raise ValueError('mapped speed proof requires original typed lease')
            contract = lease.contract
            if wire_digest(plan) == wire_digest(contract.physical_plan()):
                validate_dual_reference(contract, physical_plan=plan)
                lease.check_deadline()
                if (lease.armed_envelope is None
                        or message_bytes(lease.armed_envelope) != message_bytes(envelope)):
                    raise ValueError('mapped speed proof lacks exact armed source action')
                proof_digest = wire_digest(contract.wire_plan())
                mapped = dict(binding_id=lease.model.binding_id,
                    proof_sha256=contract.proof_sha256,
                    physical_trajectory_sha256=contract.physical_trajectory_sha256,
                    wire_trajectory_sha256=contract.wire_trajectory_sha256)
        # Ordinary synchronization/prefix actions have no matching cached
        # final plan. They retain the baseline and its continuous checks.
        if (not isinstance(audit, dict) or audit.get('trajectory_sha256') != proof_digest
                or not isinstance(cached, dict) or cached.get('plan') is None
                or wire_digest(cached['plan']) != proof_digest):
            return result
        if (not getattr(planner, 'controller_reference_guard_required', False)
                or audit.get('scope') != 'continuous_commanded_joint_velocity_including_noetic_bridge'
                or audit.get('required_time_scale') != 1.):
            raise ValueError('original source speed proof is not accepted')
        if tuple(plan.joint_trajectory.joint_names) != ARM:
            raise ValueError('source proof joint order changed')
        limits = MoveItPlanner._controller_reference_velocity_limits(planner, ARM)
        if audit.get('joint_velocity_limits_rad_s') != limits:
            raise ValueError('original speed limits changed after proof')
        if any(not math.isfinite(x) or not 0. < x <= self.global_ceiling for x in limits.values()):
            raise ValueError('source speed map exceeds frozen global ceiling')
        if getattr(planner, 'observation_path_guard_required', False):
            path_audit = getattr(planner, '_last_observation_path_audit', {})
            if path_audit.get('trajectory_sha256') != proof_digest:
                raise ValueError('source CAD proof differs from submitted action')
        # The original temporary pregrasp scope may further lower observation
        # limits. Read the actual selected map, never just the 0.08 ceiling.
        result.update(kind='original_active_planner_proof', limits=dict(limits),
                      original_planner=('observation' if planner is getattr(
                          self.gateway, '_observation_planner', None) else 'main'),
                      speed_audit_sha256=hashlib.sha256(json.dumps(audit, sort_keys=True,
                          separators=(',', ':'), allow_nan=False).encode()).hexdigest())
        if mapped is not None:
            result.update(kind='original_mapped_dual_reference_proof', mapped=mapped,
                          original_wire_plan_sha256=proof_digest)
        return result
