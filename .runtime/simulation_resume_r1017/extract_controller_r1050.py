"""Read sealed R1050 hold evidence; optional new SSD export, never motion.

The selected controller frame precedes the original failure by more than the
recorded worst gateway delivery age. It is not substituted for a live provider
call, and no q/v/a, timestamp, source cache or historical result is changed.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import struct
import sys

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(W))
from simulation_validation.evidence import reference, write_new
from simulation_validation.isolation import _storage

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
P = C/'link_r1048/experiments/gpu_render_task_r1050/physics'
G = P/'production_graph'


class Reader:
    """ROS 1 little-endian wire reader for the exact retained message types."""
    def __init__(self, raw): self.raw = raw; self.i = 0
    def unpack(self, fmt):
        values = struct.unpack_from('<'+fmt, self.raw, self.i)
        self.i += struct.calcsize('<'+fmt)
        return values[0] if len(values) == 1 else values
    def text(self):
        count = self.unpack('I'); end = self.i+count
        if end > len(self.raw): raise ValueError('truncated ROS string')
        value = self.raw[self.i:end].decode(); self.i = end; return value
    def array(self): return [self.unpack('d') for _ in range(self.unpack('I'))]
    def names(self): return [self.text() for _ in range(self.unpack('I'))]
    def header(self):
        seq, sec, nsec = self.unpack('III')
        return dict(seq=seq, stamp_ns=sec*10**9+nsec, frame_id=self.text())
    def point(self):
        return dict(positions=self.array(), velocities=self.array(),
            accelerations=self.array(), effort=self.array(), time_from_start=self.unpack('ii'))
    def finished(self):
        if self.i != len(self.raw): raise ValueError('unconsumed or truncated ROS message')


def decoded(publication):
    raw = bytes.fromhex(publication['bytes'])
    if len(raw) != publication['payload_bytes'] or hashlib.sha256(raw).hexdigest() != publication['payload_sha256']:
        raise ValueError('retained publication bytes/hash differ')
    r = Reader(raw)
    if publication['type'] == 'control_msgs/JointTrajectoryControllerState':
        value = dict(header=r.header(), joint_names=r.names(), desired=r.point(), actual=r.point(), error=r.point())
    elif publication['type'] == 'sensor_msgs/JointState':
        value = dict(header=r.header(), joint_names=r.names(), positions=r.array(), velocities=r.array(), effort=r.array())
    elif publication['type'] == 'std_msgs/String': value = dict(data=r.text())
    else: raise ValueError('unsupported retained message type')
    r.finished(); return raw, value


def sdk_words(q):
    return [min(4095, max(0, int(math.floor(((x*180./math.pi+180.)/360.*4096.)+.5)))) for x in q]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    inputs = {}; blobs = {}
    def load(relative):
        path = P/relative; raw = path.read_bytes()
        inputs[relative] = dict(path=str(path), bytes=len(raw), sha256=hashlib.sha256(raw).hexdigest())
        return json.loads(raw)
    graph = load('production_graph/results.json')
    round_result = load('round_00/results.json')
    sensor = load('sensor_process/configuration.json')
    rejected = [x for x in graph['logs'] if any('Contact linear compensation rejected:' in str(a) for a in x.get('args', []))]
    if len(rejected) != 1: raise ValueError('one original linear rejection required')
    failure_log = rejected[0]; failure = json.loads(failure_log['args'][1]); failure_ns = failure_log['now_ns']
    assert failure['code'] == 'CONTACT_LINEAR_COMPENSATION_FAILED'
    assert failure['reason'] == 'controller desired state is not a stationary hold'
    assert failure['validation_stage'] == 'nominal_continuous_geometry' and failure['execute'] is False
    assert failure['physical_reference_episode']['submissions'] == []
    epoch = sensor['epoch_ns']; model = failure['physical_reference_episode']['model']
    assert model['epoch_ns'] == epoch
    connections = [x for x in graph['connection_delivery']['connections']
        if x.get('subscriber') == '/motion_gateway' and x['topic'] in (
            '/alicia_controller/state', '/alicia_d/sdk_command', '/alicia_d/control_reference',
            '/alicia_d/accepted_joint_states', '/alicia_d/control_reference_epoch', '/alicia_d/actuation_status')]
    assert all(x['messages_queued'] == x['messages_completed'] for x in connections)
    delivery_bound = max(x['max_delivery_age_ns'] for x in connections)
    cutoff = failure_ns-delivery_bound
    topics = ('/alicia_controller/state', '/alicia_d/sdk_command', '/alicia_d/control_reference',
              '/alicia_d/accepted_joint_states', '/alicia_d/actuation_status')
    by_topic = {topic: [] for topic in topics}
    for index, pub in enumerate(graph['publications']):
        if pub['topic'] not in by_topic or not failure_ns-1_000_000_000 <= pub['delivery_ns'] <= failure_ns: continue
        raw, value = decoded(pub)
        row = dict(publication_index=index, topic=pub['topic'], type=pub['type'],
            published_source_ns=pub['delivery_ns'], wire_sha256=pub['payload_sha256'], bytes=len(raw), decoded=value)
        name = 'messages/%04d.bin' % index; blobs[name] = raw; row['wire_file'] = name
        by_topic[pub['topic']].append(row)
    selected = {}
    for topic, rows in by_topic.items():
        eligible = [x for x in rows if x['published_source_ns'] <= cutoff]
        if not eligible: raise ValueError('no delivery-bounded fresh '+topic)
        selected[topic] = eligible[-1]
    controller = selected['/alicia_controller/state']; state = controller['decoded']
    sdk = selected['/alicia_d/sdk_command']['decoded']
    wire = selected['/alicia_d/control_reference']['decoded']
    accepted = selected['/alicia_d/accepted_joint_states']['decoded']
    status = selected['/alicia_d/actuation_status']['decoded']['data']
    expected_names = ['Joint%d' % i for i in range(1, 7)]
    assert state['joint_names'] == expected_names and sdk['joint_names'] == expected_names
    assert wire['joint_names'] == accepted['joint_names'] == expected_names+['right_finger']
    assert sdk['header']['frame_id'] == 'sdk_transmitted'
    assert wire['header']['frame_id'] == 'sdk_tracking' and accepted['header']['frame_id'] == 'sdk_measured'
    assert sdk['header']['stamp_ns'] == wire['header']['stamp_ns']
    assert all(0 <= failure_ns-x['header']['stamp_ns'] <= 500_000_000 for x in [state, sdk, wire, accepted])
    assert all(x['header']['stamp_ns'] >= epoch for x in [state, sdk, wire, accepted])
    assert state['desired']['velocities'] == state['desired']['accelerations'] == [0.]*6
    assert status.startswith('CONFIRMED:')
    assert sdk_words(state['desired']['positions']) == sdk_words(sdk['positions']) == sdk_words(wire['positions'][:6])
    assert 0 <= wire['positions'][-1] <= .05 and 0 <= accepted['positions'][-1] <= .05
    controller_window = [x['decoded'] for x in by_topic['/alicia_controller/state']]
    assert all(x['desired'] == state['desired'] for x in controller_window)
    actual_max = max(abs(v) for x in controller_window for v in x['actual']['velocities'])
    sdk_window = [x['decoded'] for x in by_topic['/alicia_d/sdk_command']]
    accepted_window = [x['decoded'] for x in by_topic['/alicia_d/accepted_joint_states']]
    assert all(x['positions'] == sdk['positions'] for x in sdk_window)
    assert all(x['positions'] == accepted['positions'] for x in accepted_window)
    model_sdk = next(x for x in by_topic['/alicia_d/sdk_command']
        if x['decoded']['header']['stamp_ns'] == model['source_sdk_stamp_ns'])
    model_accepted = next(x for x in by_topic['/alicia_d/accepted_joint_states']
        if x['decoded']['header']['stamp_ns'] == model['source_accepted_stamp_ns'])
    assert model_sdk['decoded']['positions'] == model['source_sdk_positions_rad']
    assert model_accepted['decoded']['positions'][:6] == model['source_accepted_positions_rad']
    assert sdk_words(model_sdk['decoded']['positions']) == sdk_words(sdk['positions'])
    actual_path = G/'virtual_feedback.jsonl'
    inputs['production_graph/virtual_feedback.jsonl'] = reference(actual_path)
    actual_rows = []
    for number, line in enumerate(actual_path.read_bytes().splitlines(keepends=True), 1):
        row = json.loads(line)
        if (row.get('accepted') is True
                and row.get('stamp_ns') == accepted['header']['stamp_ns']):
            actual_rows.append((number, line, row))
    if len(actual_rows) != 1: raise ValueError('unique actual feedback sample for selected accepted source required')
    actual_line_number, actual_raw, actual_sample = actual_rows[0]
    assert actual_sample['public_positions'] == accepted['positions']
    assert actual_sample['velocities'][:6] == state['actual']['velocities']
    assert state['actual']['positions'] == accepted['positions'][:6]
    assert actual_sample['raw_positions_and_velocities_source'] == 'unchanged actual post-mj_step state'
    assert actual_sample['public_velocities'] == []  # original SDK wire has no velocity claim
    blobs['actual_feedback_sample.jsonl'] = actual_raw
    terminal_lines = (G/'virtual_execution/events.jsonl').read_bytes()
    inputs['production_graph/virtual_execution/events.jsonl'] = reference(G/'virtual_execution/events.jsonl')
    terminals = [json.loads(line) for line in terminal_lines.splitlines() if b'"event": "action_terminal"' in line]
    latest_terminal = max((x for x in terminals if x['source_ns'] <= failure_ns), key=lambda x:x['source_ns'])
    assert latest_terminal['state'] == 3 and latest_terminal['error_code'] == 0
    reference_path = G/'virtual_execution/physical_reference/events.jsonl'
    inputs['production_graph/virtual_execution/physical_reference/events.jsonl'] = reference(reference_path)
    last_references = {}
    for line in reference_path.read_bytes().splitlines():
        row = json.loads(line)
        if row.get('event') == 'original_reference_state' and row['source_ns'] <= failure_ns:
            last_references[row['topic']] = row
    assert len(last_references) == 2
    assert all(x['code'] == 'REFERENCE_RELEASED_SAME_WIRE' and x['phase'] == 0
        and x['evidence_valid'] and x['pending_complete'] and x['stationary']
        and not x['gated'] for x in last_references.values())
    # A raw plan survives in the original read-only service request even
    # though the publication deque no longer includes the rich plan topic.
    calls = (G/'planning_diagnostics/calls.jsonl').read_bytes()
    inputs['production_graph/planning_diagnostics/calls.jsonl'] = reference(G/'planning_diagnostics/calls.jsonl')
    matches = []
    for line in calls.splitlines():
        row = json.loads(line)
        if row.get('event') != 'begin' or row.get('call') != '/supervisor/check_contact_sequence': continue
        ref = row['request']; raw = Path(ref['path']).read_bytes()
        if hashlib.sha256(raw).hexdigest() != ref['sha256']: raise ValueError('original service request hash differs')
        if failure['plan_id'].encode() in raw: matches.append((row, raw))
    plan_call, plan_request = matches[-1]
    assert plan_call['request']['type'] == 'alicia_flexible_grasp_supervisor/CheckContactSequenceRequest'
    blobs['contact_plan.bin'] = plan_request[:-8]  # srv: Grasp6DPlan plan, time deadline
    blobs['controller_state.bin'] = blobs[controller['wire_file']]
    binding = dict(schema=1, source='unmodified original ROS publication bytes',
        wire_sha256=controller['wire_sha256'], publication_index=controller['publication_index'],
        header_stamp_ns=state['header']['stamp_ns'], published_source_ns=controller['published_source_ns'],
        joint_names=state['joint_names'], desired=state['desired'], actual=state['actual'], epoch_ns=epoch,
        failure_source_ns=failure_ns, failure=failure, selected_sdk=selected['/alicia_d/sdk_command'],
        selected_control_reference=selected['/alicia_d/control_reference'], selected_accepted=selected['/alicia_d/accepted_joint_states'],
        selected_actuation_status=selected['/alicia_d/actuation_status'],
        original_model_sdk_sample=model_sdk, original_model_accepted_sample=model_accepted,
        actual_feedback_sample=dict(line_number=actual_line_number, sha256=hashlib.sha256(actual_raw).hexdigest(),
            wire_file='actual_feedback_sample.jsonl', sample=actual_sample,
            controller_actual_velocity_exactly_matches_actual_post_step_sample=True),
        window=dict(start_ns=failure_ns-1_000_000_000, end_ns=failure_ns,
            controller_sample_count=len(controller_window), sdk_sample_count=len(sdk_window),
            accepted_sample_count=len(accepted_window), desired_complete_exact_zero_va=True,
            desired_all_fields_constant=True, successful_sdk_positions_constant=True,
            accepted_encoder_positions_constant=True, max_abs_actual_qvel_rad_s=actual_max),
        provenance=dict(positive_epoch_agrees_with_sensor_and_original_linear_model=True,
            gateway_connections=connections, recorded_max_gateway_delivery_age_ns=delivery_bound,
            selected_published_source_cutoff_ns=cutoff, latest_actual_action_terminal=latest_terminal,
            latest_original_reference_states=last_references,
            original_current_reference_provider_invoked_by_this_diagnostic=False,
            current_reference_provider_snapshot_not_retained=True,
            original_gateway_completed_command_reference_not_individually_serialized=True,
            interpretation='recorded live hold inputs qualify by names/source/epoch/stillness/paired SDK words; a future fix must invoke the original provider and retain all original ownership/completion checks'),
        raw_window=by_topic, input_refs=inputs, physical_steps_advanced=0, original_results_modified=False,
        no_motion_or_execution_authority=True)
    plan_binding = dict(schema=1, plan_id_expected=failure['plan_id'],
        wire_sha256=hashlib.sha256(blobs['contact_plan.bin']).hexdigest(), bytes=len(blobs['contact_plan.bin']),
        source_service_request=plan_call['request'], source_stamp_ns=plan_call['source_stamp_ns'],
        extraction='original request first field plan; final 8 bytes are original time deadline',
        message_definition=reference(W/'src/alicia_flexible_grasp_supervisor/srv/CheckContactSequence.srv'),
        plan_id_and_geometry_deserialization_still_required=True)
    if args.output:
        out = args.output.absolute()
        if out.parent != C or out.resolve() != out: raise ValueError('new direct campaign child required')
        storage, bound = _storage(out, 'ssd'); out.mkdir(); (out/'messages').mkdir()
        for name, raw in blobs.items():
            target = out/name
            with target.open('xb') as stream: stream.write(raw)
            if target.read_bytes() != raw: raise ValueError('export bytes changed')
        write_new(out/'controller_binding.json', dict(binding, storage_binding=bound))
        write_new(out/'contact_plan_binding.json', plan_binding)
        (out/'extractor.py').write_bytes(Path(__file__).read_bytes())
        storage.validate(out, expected=bound)
    print(json.dumps(dict(output=str(args.output) if args.output else None,
        failure_source_ns=failure_ns, controller_source_ns=state['header']['stamp_ns'],
        controller_wire_sha256=controller['wire_sha256'], window=binding['window'],
        controller_age_ms=(failure_ns-state['header']['stamp_ns'])/1e6,
        sdk_age_ms=(failure_ns-sdk['header']['stamp_ns'])/1e6,
        accepted_age_ms=(failure_ns-accepted['header']['stamp_ns'])/1e6,
        contact_plan_bytes=plan_binding['bytes'], contact_plan_sha256=plan_binding['wire_sha256'],
        provider_snapshot_missing=True, no_motion=True), ensure_ascii=False))


if __name__ == '__main__': main()
