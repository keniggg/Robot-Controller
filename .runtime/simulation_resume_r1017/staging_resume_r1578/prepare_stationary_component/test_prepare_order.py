"""Constructed component inputs, not a replay or physical simulation.

Compile unchanged production endpoints over the existing socket-free facade.
No fabricated pending flag: it is calculated by the original environment hook.
"""
import copy
import ctypes
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import subprocess

import genpy
import pytest
from actionlib_msgs.msg import GoalStatusArray
from alicia_d_driver.srv import SetPhysicalReferenceRequest, SetPhysicalReferenceResponse
from control_msgs.msg import JointTrajectoryControllerState
from sensor_msgs.msg import JointState
from std_msgs.msg import Header, String, Bool
from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.virtual_execution_reference import serialized

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
D = Path(__file__).parent
NOW = 10_000_000_000
EPOCH = 9_000_000_000
OLD = NOW - 100_000_000
DRIVER = '/alicia_d_driver_node'
HW = '/bessica_d_hw_interface'
GATEWAY = '/motion_gateway'
DRIVER_SERVICE = '/alicia_d/physical_reference'
HW_SERVICE = '/bessica_d_hw_interface/physical_reference'
JOINTS = ['Joint' + str(i) for i in range(1, 7)]
WRITTEN = [0.] * 6 + [-.025, .025]
ZERO = [0.] * 8
NOT_STATIONARY = 'REFERENCE_PREPARE_NOT_STATIONARY'
PREPARED = 'REFERENCE_PREPARED_OUTPUT_GATED'
NEGATIVE = [
    ('nonzero_velocity', NOT_STATIONARY),
    ('nonzero_acceleration', NOT_STATIONARY),
    ('wrong_request_words', NOT_STATIONARY),
    ('changed_sdk_words', 'REFERENCE_SOURCE_SAMPLE_NOT_RETAINED'),
    ('unwritten', NOT_STATIONARY),
    ('wrong_epoch', NOT_STATIONARY),
    ('wrong_caller', 'REFERENCE_MUTATION_CALLER_REJECTED'),
    ('expired_deadline', 'REFERENCE_PREPARE_BINDING_INVALID'),
    ('stale_sdk', NOT_STATIONARY),
    ('insufficient_stable_window', NOT_STATIONARY),
    ('changed_target', NOT_STATIONARY),
    ('source_sample_not_retained', 'REFERENCE_SOURCE_SAMPLE_NOT_RETAINED'),
]


def stamp(ns):
    return genpy.Time(ns // 1_000_000_000, ns % 1_000_000_000)


def wire_ref(raw):
    return dict(hex=raw.hex(), size=len(raw), sha256=hashlib.sha256(raw).hexdigest())


@pytest.fixture(scope='module')
def native():
    assert os.environ['INTEGRATED_SANDBOX'] == '1'
    assert os.readlink('/proc/self/ns/net') != os.environ['INTEGRATED_HOST_NET_NS']
    out = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    prep = json.loads((D/'PREPARATION.json').read_bytes())
    refs = prep['native_sources'] + prep['generated_header_refs']
    for item in refs:
        checked_path(item)
    binary = out/'reference_endpoints.so'
    depfile = out/'reference_endpoints.d'
    argv = ['/usr/bin/g++', '-std=c++14', '-O2', '-shared', '-fPIC',
        '-MMD', '-MF', str(depfile),
        '-I'+str(W/'src/real-arm/alicia_d_driver/include'),
        '-I'+str(W/'devel/include'), '-I/opt/ros/noetic/include',
        str(W/'simulation_validation/virtual_execution_reference.cpp'),
        '-L/opt/ros/noetic/lib', '-Wl,-rpath,/opt/ros/noetic/lib',
        '-Wl,-z,defs', '-Wl,-Bsymbolic', '-lroscpp_serialization', '-lrostime',
        '-lcpp_common', '-lcrypto', '-o', str(binary)]
    result = subprocess.run(argv, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, timeout=60)
    (out/'build.log').write_text(result.stdout)
    receipt = dict(schema=1, argv=argv, returncode=result.returncode,
        source_refs=prep['native_sources'], generated_header_refs=prep['generated_header_refs'],
        build_log=reference(out/'build.log'), clock_derivative=False,
        physical_steps=0, hardware_connected=False)
    if result.returncode:
        write_new(out/'native_build.json', receipt)
    assert result.returncode == 0, result.stdout
    dependencies = shlex.split(depfile.read_text().replace('\\\n', ' ').split(':', 1)[1])
    project = sorted({str(Path(p).resolve()) for p in dependencies
        if W == Path(p).resolve() or W in Path(p).resolve().parents})
    assert project == sorted(item['path'] for item in refs)
    audit = subprocess.run(['/usr/bin/readelf', '-d', str(binary)],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=10)
    (out/'dynamic_link_audit.txt').write_text(audit.stdout)
    needed = re.findall(r'\(NEEDED\).*\[(.*?)\]', audit.stdout)
    assert audit.returncode == 0 and needed
    assert not any(n.startswith(('libroscpp.so', 'librosconsole', 'libxmlrpcpp', 'libros_transport')) for n in needed)
    for item in refs:
        checked_path(item)
    receipt.update(binary=reference(binary), dependency_file=reference(depfile),
        project_dependencies=project, nonproject_dependencies=[p for p in dependencies if p not in project],
        dynamic_audit=reference(out/'dynamic_link_audit.txt'), needed_libs=needed,
        source_bytes_unchanged=True, generated_headers_are_separately_bound=True)
    write_new(out/'native_build.json', receipt)
    lib = ctypes.CDLL(str(binary))
    ptr = ctypes.c_void_p
    u = ctypes.c_uint64
    bp = ctypes.POINTER(ctypes.c_uint8)
    dp = ctypes.POINTER(ctypes.c_double)
    signatures = {
        'new': ([u, ctypes.c_double, ctypes.c_double, u, u], ptr),
        'delete': ([ptr], None), 'error': ([ptr], ctypes.c_char_p),
        'inject': ([ptr, ctypes.c_char_p, ctypes.c_char_p, bp, ctypes.c_size_t, u], ctypes.c_int),
        'call': ([ptr, ctypes.c_char_p, ctypes.c_char_p, bp, ctypes.c_size_t, u], ctypes.c_int),
        'response': ([ptr], bp), 'response_size': ([ptr], ctypes.c_size_t),
        'environment': ([ptr, ctypes.c_int, u, dp, dp, dp], ctypes.c_int),
    }
    for name, (argtypes, restype) in signatures.items():
        method = getattr(lib, 'virtual_reference_'+name)
        method.argtypes = argtypes
        method.restype = restype
    return lib


class Pair:
    def __init__(self, lib, nodeid):
        self.lib = lib
        self.handle = lib.virtual_reference_new(EPOCH, .5, .05, 0, 0)
        assert self.handle, 'unchanged native endpoint construction failed'
        self.now = NOW
        self.receipt = dict(nodeid=nodeid, fixture_kind='constructed_fixed_component_input',
            replay_of_1599=False, actual_physics_evidence=False, physical_steps=0,
            hardware_connected=False, fresh_native_handle=True, events=[])

    def check(self, ok):
        assert ok == 1, self.lib.virtual_reference_error(self.handle).decode()

    def environment(self, ns=OLD, written=WRITTEN, target=WRITTEN, velocity=ZERO):
        arrays = [(ctypes.c_double*8)(*v) for v in (written, target, velocity)]
        self.check(self.lib.virtual_reference_environment(self.handle, 1, ns, *arrays))
        self.receipt['events'].append(dict(event='constructed_committed_environment',
            stamp_ns=ns, written=list(written), target=list(target), velocity=list(velocity),
            no_pending_flag_argument=True))

    def inject(self, topic, caller, message):
        raw = serialized(message)
        buf = (ctypes.c_uint8*len(raw)).from_buffer_copy(raw)
        self.check(self.lib.virtual_reference_inject(self.handle, topic.encode(), caller.encode(), buf, len(raw), self.now))
        self.receipt['events'].append(dict(event='original_serialized_subscriber_delivery',
            topic=topic, caller=caller, now_ns=self.now, message=wire_ref(raw)))

    def sdk(self, ns, first=0.):
        msg = JointState()
        msg.header.stamp = stamp(ns)
        msg.header.frame_id = 'sdk_transmitted'
        msg.name = JOINTS
        msg.position = [first]+[0.]*5
        self.inject('/alicia_d/sdk_command', DRIVER, msg)

    def encoder(self, ns):
        msg = JointState()
        msg.header.stamp = stamp(ns)
        msg.header.frame_id = 'sdk_measured'
        msg.name = JOINTS + ['right_finger']
        msg.position = [0.]*6 + [.025]
        self.inject('/alicia_d/accepted_joint_states', DRIVER, msg)

    def controller(self, ns=OLD, acceleration=0.):
        msg = JointTrajectoryControllerState()
        msg.header.stamp = stamp(ns)
        msg.joint_names = JOINTS
        msg.desired.positions = [0.]*6
        msg.desired.velocities = [0.]*6
        msg.desired.accelerations = [acceleration]+[0.]*5
        self.inject('/alicia_controller/state', HW, msg)

    def idle(self, ns=OLD):
        msg = GoalStatusArray()
        msg.header.stamp = stamp(ns)
        self.inject('/alicia_controller/follow_joint_trajectory/status', HW, msg)

    def seed(self, short=False):
        self.inject('/alicia_d/control_reference_epoch', DRIVER, Header(stamp=stamp(EPOCH)))
        self.inject('/alicia_d/actuation_status', DRIVER, String(data='CONFIRMED: component'))
        self.inject('/gui/joint_direct_mode', GATEWAY, Bool(data=False))
        times = ([NOW-200_000_000, NOW-150_000_000, OLD] if short else
            [NOW-v*100_000_000 for v in (5, 4, 3, 2, 1)])
        for ns in times:
            self.sdk(ns)
            self.encoder(ns)
        self.controller()
        self.idle()
        self.environment()

    def call(self, request, service=DRIVER_SERVICE, caller=GATEWAY):
        raw = request if isinstance(request, bytes) else serialized(request)
        buf = (ctypes.c_uint8*len(raw)).from_buffer_copy(raw)
        self.check(self.lib.virtual_reference_call(self.handle, service.encode(), caller.encode(), buf, len(raw), self.now))
        reply = ctypes.string_at(self.lib.virtual_reference_response(self.handle),
            self.lib.virtual_reference_response_size(self.handle))
        response = SetPhysicalReferenceResponse().deserialize(reply)
        self.receipt['events'].append(dict(event='original_typed_service', service=service,
            caller=caller, now_ns=self.now, request=wire_ref(raw), response=wire_ref(reply),
            success=response.success, code=response.code, pending_complete=response.state.pending_complete,
            stationary=response.state.stationary, sdk_stamp_ns=response.state.sdk_stamp_ns,
            encoder_stamp_ns=response.state.encoder_stamp_ns, phase=response.state.phase))
        return response

    def ready(self):
        q = SetPhysicalReferenceRequest(operation=SetPhysicalReferenceRequest.QUERY)
        r = self.call(q)
        assert r.success and r.state.pending_complete and r.state.stationary
        assert r.state.sdk_stamp_ns == OLD and r.state.encoder_stamp_ns == OLD


@pytest.fixture
def pair(native, request):
    p = Pair(native, request.node.nodeid)
    try:
        yield p
    finally:
        native.virtual_reference_delete(p.handle)
        p.receipt['native_handle_destroyed'] = True
        out = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])/'case_receipts'
        out.mkdir(exist_ok=True)
        name = hashlib.sha256(request.node.nodeid.encode()).hexdigest()+'.json'
        write_new(out/name, p.receipt)


def request():
    return SetPhysicalReferenceRequest(operation=SetPhysicalReferenceRequest.PREPARE,
        request_sequence=1, binding_id='constructed-binding', owner_token='constructed-owner',
        episode_id='constructed-episode', epoch_ns=EPOCH, selection_generation=1,
        plan_sha256='a'*64, model_sha256='b'*64, bias_rad=[0.]*6,
        baseline_sdk_counts=[2048]*6, source_sdk_stamp_ns=OLD, source_encoder_stamp_ns=OLD,
        controller_stamp_ns=OLD, issued_ns=NOW, deadline_ns=NOW+3_000_000_000,
        maximum_duration_sec=3., episode_deadline_ns=NOW+3_000_000_000,
        episode_duration_sec=3., stop_duration_sec=.5)


def expect(r, code, success=False):
    assert r.success is success and r.code == code


def test_commit_before_delivery_reuses_identical_prepare(pair):
    pair.seed()
    pair.ready()
    raw = serialized(request())
    pair.environment(NOW)
    rejected = pair.call(raw)
    expect(rejected, NOT_STATIONARY)
    assert rejected.state.pending_complete is False
    pair.sdk(NOW)
    accepted = pair.call(raw)
    expect(accepted, PREPARED, True)
    # Original service retains the requested old sample after computing pending
    # from the newly delivered latest sample, before invoking the original core.
    assert accepted.state.pending_complete and accepted.state.stationary
    assert accepted.state.sdk_stamp_ns == OLD
    expect(pair.call(raw, HW_SERVICE), PREPARED, True)
    calls = [e for e in pair.receipt['events'] if e['event']=='original_typed_service' and e['request']['hex']==raw.hex()]
    assert len(calls) == 3 and len({e['request']['sha256'] for e in calls}) == 1
    pair.receipt['identical_prepare_wire_for_all_retries'] = True


def test_commit_then_delivery_before_first_prepare(pair):
    pair.seed()
    pair.ready()
    raw = serialized(request())
    pair.environment(NOW)
    pair.sdk(NOW)
    accepted = pair.call(raw)
    expect(accepted, PREPARED, True)
    assert accepted.state.pending_complete and accepted.state.stationary
    assert accepted.state.sdk_stamp_ns == OLD
    expect(pair.call(raw, HW_SERVICE), PREPARED, True)
    pair.receipt['original_commit_then_delivery_order_without_failed_prepare'] = True


def test_delivery_before_commit_reuses_identical_prepare(pair):
    pair.seed()
    pair.ready()
    raw = serialized(request())
    pair.sdk(NOW)
    rejected = pair.call(raw)
    expect(rejected, NOT_STATIONARY)
    assert rejected.state.pending_complete is False
    pair.environment(NOW)
    accepted = pair.call(raw)
    expect(accepted, PREPARED, True)
    assert accepted.state.pending_complete and accepted.state.sdk_stamp_ns == OLD
    expect(pair.call(raw, HW_SERVICE), PREPARED, True)
    calls = [e for e in pair.receipt['events'] if e['event']=='original_typed_service' and e['request']['hex']==raw.hex()]
    assert len(calls) == 3 and len({e['request']['sha256'] for e in calls}) == 1
    pair.receipt['identical_prepare_wire_for_all_retries'] = True
    pair.receipt['reverse_order_is_a_constructed_control_not_an_observed_1599_sequence'] = True


@pytest.mark.parametrize('kind,code', NEGATIVE, ids=[k for k, _ in NEGATIVE])
def test_original_rejections(pair, kind, code):
    pair.seed(short=kind == 'insufficient_stable_window')
    if kind != 'insufficient_stable_window':
        pair.ready()
    r = request()
    caller = GATEWAY
    if kind == 'nonzero_velocity':
        v = ZERO.copy(); v[0] = .001
        pair.environment(velocity=v)
    elif kind == 'nonzero_acceleration':
        pair.controller(NOW, acceleration=.001)
    elif kind == 'wrong_request_words':
        r.baseline_sdk_counts = [2049]+[2048]*5
    elif kind == 'changed_sdk_words':
        q = 2.*3.141592653589793/4096
        written = WRITTEN.copy(); written[0] = q
        pair.environment(NOW, written=written, target=written)
        pair.sdk(NOW, first=q)
    elif kind == 'unwritten':
        pair.environment(0)
    elif kind == 'wrong_epoch':
        r.epoch_ns = EPOCH+1
    elif kind == 'wrong_caller':
        caller = '/unauthorized_component_caller'
    elif kind == 'expired_deadline':
        r.deadline_ns = NOW
        r.episode_deadline_ns = NOW
    elif kind == 'stale_sdk':
        for ns in [NOW, NOW+100_000_000, NOW+200_000_000, NOW+300_000_000, NOW+400_000_000, NOW+401_000_000]:
            pair.now = ns
            pair.encoder(ns)
        pair.controller(pair.now); pair.idle(pair.now)
        r.issued_ns = pair.now  # Frozen before the only PREPARE; no retry renewal.
        r.source_encoder_stamp_ns = pair.now
        r.controller_stamp_ns = pair.now
    elif kind == 'changed_target':
        target = WRITTEN.copy(); target[0] = .01
        pair.environment(target=target)
    elif kind == 'source_sample_not_retained':
        r.source_sdk_stamp_ns = OLD+1
    expect(pair.call(serialized(r), caller=caller), code)
    pair.receipt['negative_control'] = kind
    pair.receipt['expected_rejection'] = code


def test_changed_owner_after_prepare_is_rejected(pair):
    pair.seed()
    pair.ready()
    r = request()
    expect(pair.call(serialized(r)), PREPARED, True)
    changed = copy.deepcopy(r)
    changed.operation = changed.COMMIT
    changed.request_sequence = 2
    changed.owner_token = 'different-owner'
    expect(pair.call(serialized(changed)), 'REFERENCE_BOUND_DESCRIPTOR_CHANGED')
    pair.receipt['negative_control'] = 'changed_owner_after_prepare'
    pair.receipt['expected_rejection'] = 'REFERENCE_BOUND_DESCRIPTOR_CHANGED'
