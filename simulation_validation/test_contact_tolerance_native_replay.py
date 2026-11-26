"""Original Python producer -> original native binder on synthetic geometry.

No retained historical ARM request is available. The geometry, trajectories,
action identities and proof witness below are explicitly synthetic; only the
production source and controller configuration are bound to the frozen run.
Run through run_isolated with SIMULATION_CONTACT_TOLERANCE_CRITERIA set to the
reviewed criteria.json. This module never initializes ROS or creates services.
"""
from copy import deepcopy
import hashlib
import io
import json
import math
import os
from pathlib import Path
import re
import struct
import subprocess
from types import SimpleNamespace as NS

import pytest
from _pytest.monkeypatch import MonkeyPatch


WORKSPACE = Path(__file__).resolve().parents[1]
PRODUCER = WORKSPACE/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/contact_linear_reference.py'
INCLUDE = WORKSPACE/'src/real-arm/alicia_d_driver/include'
NATIVE_SOURCE = Path(__file__).with_name('contact_tolerance_native_replay.cpp')
NAMES = ['Joint%d' % i for i in range(1, 7)]


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def serialized(message):
    stream = io.BytesIO(); message.serialize(stream); return stream.getvalue()


def next_positive_float(value):
    """Next binary64 value for positive finite input; Python 3.8 compatible."""
    assert math.isfinite(value) and value > 0.
    bits = struct.unpack('>Q', struct.pack('>d', value))[0]
    return struct.unpack('>d', struct.pack('>Q', bits+1))[0]


def bound_json(record):
    raw = Path(record['path']).read_bytes()
    assert sha(raw) == record['sha256'], 'frozen diagnostic input changed'
    return json.loads(raw)


def source_digest(manifest, path):
    if isinstance(manifest, dict):
        if str(path) in manifest: return manifest[str(path)]
        for value in manifest.values():
            found = source_digest(value, path)
            if found is not None: return found
    elif isinstance(manifest, list):
        for value in manifest:
            found = source_digest(value, path)
            if found is not None: return found
    return None


@pytest.fixture(scope='module')
def frozen():
    path = os.environ.get('SIMULATION_CONTACT_TOLERANCE_CRITERIA')
    assert path, 'explicit frozen SIMULATION_CONTACT_TOLERANCE_CRITERIA required'
    criteria = json.loads(Path(path).read_bytes())
    assert criteria['historical_byte_replay_claimed'] is False
    assert criteria['maximum_complete_task_entries'] == 0
    config = bound_json(criteria['actual_config'])
    manifest = bound_json(criteria['source_manifest'])
    files = [PRODUCER] + [INCLUDE/'alicia_d_driver'/name for name in (
        'physical_reference_transport.hpp', 'physical_reference_contract.hpp', 'sdk_position_codec.hpp')]
    sources = {}
    for source in files:
        actual = sha(source.read_bytes())
        assert source_digest(manifest, source) == actual, 'original source differs from frozen run'
        sources[str(source)] = actual
    assert [config['constraints'][name]['trajectory'] for name in NAMES] == [.12]*6
    return NS(criteria=criteria, constraints=deepcopy(config['constraints']), sources=sources,
        criteria_sha256=sha(Path(path).read_bytes()))


@pytest.fixture(scope='module')
def api(frozen):
    with MonkeyPatch().context() as patch:
        for path in ('/opt/ros/noetic/lib/python3/dist-packages',
                WORKSPACE/'devel/lib/python3/dist-packages',
                WORKSPACE/'src/alicia_flexible_grasp_supervisor/src'):
            patch.syspath_prepend(str(path))
        import rospy
        from alicia_d_driver.srv import SetPhysicalReferenceRequest
        from control_msgs.msg import FollowJointTrajectoryActionGoal
        from moveit_msgs.msg import RobotTrajectory
        from trajectory_msgs.msg import JointTrajectoryPoint
        from alicia_flexible_grasp.robot import contact_linear_reference as producer
        from alicia_flexible_grasp.robot.observation_path_guard import ObservationPathError, wire_digest
        assert Path(producer.__file__).resolve() == PRODUCER.resolve()
        yield NS(rospy=rospy, request=SetPhysicalReferenceRequest, action=FollowJointTrajectoryActionGoal,
            plan=RobotTrajectory, point=JointTrajectoryPoint, producer=producer,
            error=ObservationPathError, wire_digest=wire_digest)


@pytest.fixture(scope='module')
def native(frozen, tmp_path_factory):
    root = tmp_path_factory.mktemp('contact_tolerance_native')
    binary = root/'original_binder'
    command = ['/usr/bin/g++', '-std=c++14', '-O2', '-I'+str(INCLUDE),
        '-I'+str(WORKSPACE/'devel/include'), '-I/opt/ros/noetic/include', str(NATIVE_SOURCE),
        '-L/opt/ros/noetic/lib', '-Wl,-rpath,/opt/ros/noetic/lib',
        '-lroscpp_serialization', '-lrostime', '-lcpp_common', '-lcrypto', '-o', str(binary)]
    built = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, timeout=60)
    (root/'build.log').write_text(built.stdout)
    assert built.returncode == 0, built.stdout
    audit = subprocess.run(['/usr/bin/readelf', '-d', str(binary)], stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT, text=True, timeout=10)
    (root/'dynamic_link_audit.txt').write_text(audit.stdout)
    needed = re.findall(r'\(NEEDED\).*\[(.*?)\]', audit.stdout)
    assert audit.returncode == 0 and needed
    assert not any(name.startswith(('libroscpp.so', 'librosconsole', 'libxmlrpcpp', 'libros_transport'))
        for name in needed), 'binder component must not link ROS transport'
    (root/'source_binding.json').write_text(json.dumps(dict(
        scope='synthetic_original_python_producer_and_native_binder', historical_raw_replay=False,
        physical_steps=0, criteria_sha256=frozen.criteria_sha256, original_sources=frozen.sources,
        native_source_sha256=sha(NATIVE_SOURCE.read_bytes()), binary_sha256=sha(binary.read_bytes()),
        command=command, needed_libraries=needed), indent=2)+'\n')

    def invoke(request=None, *, configured_stop=.5, raw=None):
        packet = serialized(request) if raw is None else raw
        result = subprocess.run([str(binary), str(configured_stop)], input=packet,
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=5)
        if raw is not None: return result
        assert result.returncode == 0, result.stderr.decode(errors='replace')
        value = json.loads(result.stdout)
        assert value['scope'] == 'synthetic_original_native_binding_component'
        assert value['historical_raw_replay'] is value['arm_called'] is False
        assert value['physical_steps'] == 0
        return value
    return invoke


def rehash(request):
    request.physical_trajectory_sha256 = sha(serialized(request.action_goal.goal.trajectory))
    request.wire_trajectory_sha256 = sha(serialized(request.wire_trajectory))


def producer_case(api, constraints, positions=None, bias=None):
    """Valid *synthetic* audit inputs; no CAD proof or physical run is claimed."""
    positions = list(positions if positions is not None else [-.4, -.49451705649463357, .5, -.1, .2, -.6])
    bias = list(bias if bias is not None else [0., 13.*2.*math.pi/4096., 0., 0., 0., 0.])
    wire = api.plan(); tr = wire.joint_trajectory
    tr.joint_names = list(NAMES); tr.header.seq = 7
    tr.header.frame_id = 'base_link'; tr.header.stamp = api.rospy.Time(11, 17)
    for i in range(3):
        point = api.point(); point.positions = [q+i*.003*(j+1) for j,q in enumerate(positions)]
        point.velocities = [0.]*6; point.accelerations = [0.]*6
        point.time_from_start = api.rospy.Duration(i, 0); tr.points.append(point)
    physical = deepcopy(wire)
    for point in physical.joint_trajectory.points:
        point.positions = [q-b for q,b in zip(point.positions, bias)]
    reference = NS(positions=tuple(physical.joint_trajectory.points[0].positions),
        velocities=(0.,)*6, accelerations=(0.,)*6)
    geometry = dict(trajectory_sha256=api.wire_digest(physical),
        scope='continuous_commanded_Link6_Link7_Link8_only',
        bridge='stationary_desired_to_first_positive_time_waypoint',
        bridge_start_joint_positions_rad=list(reference.positions), following_support=None,
        plan_id='synthetic-native-tolerance-witness', scene_sha256='a'*64, model_sha256='b'*64,
        certified_minimum_clearance_m=.004, opening_width_m=.03,
        target_cad_projection=dict(target_envelope_unchanged=True, support_and_palm_checks_unchanged=True))
    audit = api.producer.build_contact_linear_audit(physical, geometry, reference=reference,
        constraints=constraints, stop_duration=.5, collision_state_checks=1,
        gripper_geometry_snapshot={'synthetic_geometry_fixture': True}, reference_domain='physical')
    goal = api.producer.bound_contact_linear_action_goal(physical, audit, constraints, .5, reference=reference)
    request = api.request(); request.operation = request.ARM
    request.binding_id = 'synthetic-binding'; request.goal_token = 'synthetic-one-use-goal'
    request.bias_rad = bias; request.stop_duration_sec = .5; request.proof_sha256 = 'c'*64
    request.action_goal = api.action(); request.action_goal.header.stamp = api.rospy.Time(10, 17)
    request.action_goal.goal_id.id = '/synthetic-tolerance-witness'
    request.action_goal.goal_id.stamp = api.rospy.Time(10, 11)
    request.action_goal.goal = goal; request.wire_trajectory = deepcopy(tr); rehash(request)
    return NS(request=request, wire=wire, physical=physical, reference=reference,
        audit=audit, geometry=geometry, constraints=constraints)


def with_path_cap(request, cap):
    controlled = deepcopy(request)
    for tolerance in controlled.action_goal.goal.path_tolerance:
        tolerance.position = min(tolerance.position, cap)
    return controlled


def rejected(result):
    assert result['accepted'] is False
    assert result['code'] == 'REFERENCE_ARM_TRAJECTORY_BINDING_INVALID'


def test_actual_original_python_producer_emits_frozen_012_native_rejects_only_cap_control_passes(api, frozen, native):
    before = json.dumps(frozen.constraints, sort_keys=True)
    case = producer_case(api, frozen.constraints)
    assert [t.position for t in case.request.action_goal.goal.path_tolerance] == [.12]*6
    rejected(native(case.request))
    controlled = with_path_cap(case.request, .09)
    assert native(controlled)['accepted'] is True
    restored = deepcopy(controlled)
    for t in restored.action_goal.goal.path_tolerance: t.position = .12
    assert serialized(restored) == serialized(case.request)  # Exactly one declared factor.
    assert case.audit['controller_constraints_snapshot'] == frozen.constraints
    assert json.dumps(frozen.constraints, sort_keys=True) == before


@pytest.mark.parametrize('positions,bias', [
    ([0.]*6, [0.]*6),
    ([-.4, -.49451705649463357, .5, -.1, .2, -.6], [0., 13.*2.*math.pi/4096., 0., 0., 0., 0.]),
    ([-.9, .2, -.3, 1.1, -.6, .8], [2.*math.pi/4096., 0., -4.*math.pi/4096., 8.*math.pi/4096., 0., 0.]),
    ([-.0015339807878856412, -.3911651009108385, .7286408742456795, .013805827090970769,
      -.9633399347921827, -1.564660403643354], [0., .012271846303085143, .006135923151542433, 0., 0., 0.]),
])
@pytest.mark.parametrize('cap', [.09, .035])
def test_native_tighter_limits_keep_varied_positions_and_biases(api, frozen, native, positions, bias, cap):
    case = producer_case(api, deepcopy(frozen.constraints), positions, bias)
    request = with_path_cap(case.request, cap)
    assert native(request)['accepted'] is True
    assert serialized(request.wire_trajectory) == serialized(case.request.wire_trajectory)
    assert request.physical_trajectory_sha256 == case.request.physical_trajectory_sha256


def test_original_producer_preserves_per_joint_stricter_positive_configuration(api, frozen, native):
    constraints = deepcopy(frozen.constraints); limits = [.035, .02, .09, .005, .075, .06]
    for name, value in zip(NAMES, limits): constraints[name]['trajectory'] = value
    case = producer_case(api, constraints)
    assert [t.position for t in case.request.action_goal.goal.path_tolerance] == limits
    assert native(case.request)['accepted'] is True


@pytest.mark.parametrize('limits', [[.12]*6, [.035, .02, .12, .005, .09, .06]])
def test_actual_candidate_python_goal_passes_unchanged_native_binder(api, frozen, native, limits):
    from .contact_linear_tolerance_candidate import derive
    constraints = deepcopy(frozen.constraints)
    for name, value in zip(NAMES, limits): constraints[name]['trajectory'] = value
    case = producer_case(api, constraints); before = deepcopy(case.audit); records = []
    candidate = derive(api.producer.bound_contact_linear_action_goal, audit=records.append)
    request = deepcopy(case.request)
    request.action_goal.goal = candidate(case.physical, case.audit, constraints, .5, reference=case.reference)
    rehash(request)
    assert [t.position for t in request.action_goal.goal.path_tolerance] == [min(v, .09) for v in limits]
    assert serialized(request) == serialized(with_path_cap(case.request, .09))
    assert native(request)['accepted'] is True
    assert case.audit == before and [constraints[n]['trajectory'] for n in NAMES] == limits
    assert len(records) == 1 and records[0]['configured_path_position_tolerance_rad'] == limits


@pytest.mark.parametrize('joint', range(6))
def test_each_joint_over_cap_rejected_independently(api, frozen, native, joint):
    request = with_path_cap(producer_case(api, deepcopy(frozen.constraints)).request, .09)
    request.action_goal.goal.path_tolerance[joint].position = next_positive_float(.09)
    rejected(native(request))


@pytest.mark.parametrize('value', [0., -1., True, float('nan'), float('inf'), None, '0.09'])
def test_original_producer_rejects_invalid_configured_path_values(api, frozen, value):
    constraints = deepcopy(frozen.constraints); constraints['Joint3']['trajectory'] = value
    with pytest.raises(api.error): producer_case(api, constraints)


@pytest.mark.parametrize('value', [0., -1., float('nan'), float('inf')])
def test_native_rejects_invalid_path_values_even_for_serializable_requests(api, frozen, native, value):
    request = with_path_cap(producer_case(api, deepcopy(frozen.constraints)).request, .09)
    request.action_goal.goal.path_tolerance[2].position = value
    rejected(native(request))


@pytest.mark.parametrize('mutation', [
    'physical_mapping', 'wire_mapping', 'physical_digest', 'wire_digest', 'header_stamp',
    'header_sequence', 'header_frame', 'relative_time_mismatch', 'relative_time_duplicate',
    'relative_time_negative', 'velocity_mismatch', 'acceleration_mismatch', 'effort_mismatch',
    'nonfinite_derivative', 'short_derivative', 'stop_mismatch', 'stop_nan', 'goal_overcap',
    'goal_velocity_overcap', 'goal_velocity_negative', 'goal_acceleration', 'path_velocity',
    'path_acceleration', 'duplicate_path_name', 'duplicate_goal_name', 'missing_tolerance',
    'bad_joint_names', 'short_positions', 'single_point', 'point_count_mismatch', 'grace_zero', 'grace_overcap',
])
def test_original_native_other_contract_guards_remain_rejected(api, frozen, native, mutation):
    request = with_path_cap(producer_case(api, deepcopy(frozen.constraints)).request, .09)
    physical = request.action_goal.goal.trajectory; wire = request.wire_trajectory
    goal = request.action_goal.goal
    if mutation == 'physical_mapping': physical.points[1].positions[2] += .001
    elif mutation == 'wire_mapping': wire.points[1].positions[2] += .001
    elif mutation == 'header_stamp': wire.header.stamp.nsecs += 1
    elif mutation == 'header_sequence': wire.header.seq += 1
    elif mutation == 'header_frame': wire.header.frame_id = 'changed'
    elif mutation == 'relative_time_mismatch': wire.points[1].time_from_start.nsecs += 1
    elif mutation == 'relative_time_duplicate':
        physical.points[1].time_from_start = wire.points[1].time_from_start = api.rospy.Duration(0, 0)
    elif mutation == 'relative_time_negative':
        physical.points[0].time_from_start = wire.points[0].time_from_start = api.rospy.Duration(-1, 0)
    elif mutation == 'velocity_mismatch': wire.points[1].velocities[2] = .001
    elif mutation == 'acceleration_mismatch': wire.points[1].accelerations[2] = .001
    elif mutation == 'effort_mismatch': wire.points[1].effort = [0.]*6
    elif mutation == 'nonfinite_derivative':
        physical.points[1].accelerations[2] = wire.points[1].accelerations[2] = float('nan')
    elif mutation == 'short_derivative': physical.points[1].velocities = wire.points[1].velocities = [0.]*5
    elif mutation == 'stop_mismatch': request.stop_duration_sec = .6
    elif mutation == 'stop_nan': request.stop_duration_sec = float('nan')
    elif mutation == 'goal_overcap': goal.goal_tolerance[2].position = .035001
    elif mutation == 'goal_velocity_overcap': goal.goal_tolerance[2].velocity = .030001
    elif mutation == 'goal_velocity_negative': goal.goal_tolerance[2].velocity = -.001
    elif mutation == 'goal_acceleration': goal.goal_tolerance[2].acceleration = .001
    elif mutation == 'path_velocity': goal.path_tolerance[2].velocity = .001
    elif mutation == 'path_acceleration': goal.path_tolerance[2].acceleration = .001
    elif mutation == 'duplicate_path_name': goal.path_tolerance[2].name = 'Joint1'
    elif mutation == 'duplicate_goal_name': goal.goal_tolerance[2].name = 'Joint1'
    elif mutation == 'missing_tolerance': goal.path_tolerance.pop()
    elif mutation == 'bad_joint_names': physical.joint_names[2] = wire.joint_names[2] = 'wrong'
    elif mutation == 'short_positions': physical.points[1].positions.pop()
    elif mutation == 'single_point': physical.points = physical.points[:1]; wire.points = wire.points[:1]
    elif mutation == 'point_count_mismatch': wire.points.pop()
    elif mutation == 'grace_zero': goal.goal_time_tolerance = api.rospy.Duration(0, 0)
    elif mutation == 'grace_overcap': goal.goal_time_tolerance = api.rospy.Duration(31, 0)
    rehash(request)  # Prevent an unrelated stale digest from masking the tested guard.
    if mutation == 'physical_digest': request.physical_trajectory_sha256 = '0'*64
    elif mutation == 'wire_digest': request.wire_trajectory_sha256 = '0'*64
    rejected(native(request))


@pytest.mark.parametrize('configured_stop', [0., -1., 31., float('nan'), float('inf')])
def test_native_rejects_invalid_independent_stop_configuration(api, frozen, native, configured_stop):
    request = with_path_cap(producer_case(api, deepcopy(frozen.constraints)).request, .09)
    request.stop_duration_sec = configured_stop
    rejected(native(request, configured_stop=configured_stop))


@pytest.mark.parametrize('mutation', ['empty', 'truncated', 'trailing'])
def test_bridge_rejects_malformed_typed_bytes_without_calling_an_endpoint(api, frozen, native, mutation):
    raw = serialized(with_path_cap(producer_case(api, deepcopy(frozen.constraints)).request, .09))
    if mutation == 'empty': raw = b''
    elif mutation == 'truncated': raw = raw[:-1]
    else: raw += b'unconsumed'
    result = native(raw=raw)
    assert result.returncode == 2 and result.stdout == b''
    assert result.stderr == b'malformed synthetic typed request\n'
