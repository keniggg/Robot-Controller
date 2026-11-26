"""Reconcile already extracted R4 synchronization bytes; no ROS/device/bag I/O."""
import base64
from collections import defaultdict
import gzip
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import sys

W = Path(__file__).resolve().parents[2]
B = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
M = B/'maintenance/r27_observation_planning_20261102'
P = M/'planar_target_attempt_20261104_r4'
S = B/'ros_log/full_latest_r29_contact_wire_manual_20261104_r1'
OUT = P/'bootstrap_prefix_cause_review_r1'


def ref(path):
    return dict(path=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def read(reference):
    path=Path(reference['path'])
    assert ref(path)==reference
    return json.loads(path.read_bytes())


def words(positions):
    return [min(4095,max(0,int(math.floor((v*180./math.pi+180.)/360.*4096.+.5)))) for v in positions]


def main():
    assert __debug__ and sys.flags.no_user_site
    index_ref=dict(path=str(P/'closed_record_analysis_r2/selected_raw_payload_index.json'),
        sha256='bf41ca513ad8682cb4cb8b4283a8aa5565ad93dc613e8bb553c3e5f5775c5d09')
    index=read(index_ref)
    sys.path.insert(0,str(W/'tools'))
    from experiment_storage import select
    storage=select('ssd')
    binding=storage.validate(OUT,expected=index['storage_binding'])
    assert ref(Path(index['payloads']['path']))==index['payloads']
    decoder_path=P/'pure_message_decoder_r1.py'
    assert ref(decoder_path)['sha256']=='cbc107d898f268d08ee79029b5c0243fc8da4c2d68de98bb93fc04cef5bc57f1'
    spec=importlib.util.spec_from_file_location('_pure_r4_decoder',decoder_path)
    decoder=importlib.util.module_from_spec(spec);spec.loader.exec_module(decoder)
    topics={'/alicia_controller/command','/alicia_controller/state','/joint_commands','/joint_states',
        '/alicia_d/sdk_command','/alicia_d/control_reference','/alicia_d/accepted_joint_states'}
    connections={v['topic']:v for v in index['connections']}
    rows=defaultdict(list)
    with gzip.open(index['payloads']['path'],'rt') as stream:
        for line in stream:
            row=json.loads(line)
            if row['topic'] not in topics:continue
            raw=base64.b64decode(row['serialized_base64'],validate=True)
            assert hashlib.sha256(raw).hexdigest()==row['serialized_sha256']
            connection=connections[row['topic']]
            message=decoder.decode(raw,connection['message_definition'],connection['type'])
            rows[row['topic']].append(dict(bag_stamp_ns=row['bag_stamp_ns'],
                serialized_sha256=row['serialized_sha256'],message=message))
    assert all(len(rows[t])==index['topic_counts'][t] for t in topics)
    arm_names=['Joint%d'%i for i in range(1,7)]

    def q(message):
        return [dict(zip(message['name'],message['position']))[n] for n in arm_names]

    commands=rows['/alicia_d/sdk_command'];references=rows['/alicia_d/control_reference']
    assert len(commands)==len(references)==31
    command_by_stamp={r['message']['header']['stamp_ns']:r for r in commands}
    reference_by_stamp={r['message']['header']['stamp_ns']:r for r in references}
    assert command_by_stamp.keys()==reference_by_stamp.keys() and len(command_by_stamp)==31
    baseline=q(commands[0]['message']);baseline_words=words(baseline)
    for stamp,row in command_by_stamp.items():
        reference=reference_by_stamp[stamp]
        assert row['message']['header']['frame_id']=='sdk_transmitted'
        assert reference['message']['header']['frame_id']=='sdk_tracking'
        assert q(row['message'])==q(reference['message'])==baseline
        assert words(q(row['message']))==baseline_words
    assert len(rows['/alicia_controller/command'])==len(rows['/joint_commands'])==1
    hold=rows['/alicia_controller/command'][0]
    explicit=rows['/joint_commands'][0]
    assert hold['message']['joint_names']==arm_names
    assert hold['message']['points'][0]['positions']==baseline
    assert hold['message']['points'][0]['time_from_start']==20_000_000
    assert explicit['message']['header']['frame_id']=='motion_gateway_reference_sync'
    assert q(explicit['message'])==baseline

    controller=rows['/alicia_controller/state']
    assert all(row['message']['joint_names']==arm_names for row in controller)
    assert all(row['message']['desired']['positions']==baseline for row in controller)
    assert all(all(v==0. for v in row['message']['desired']['velocities']+row['message']['desired']['accelerations']) for row in controller)
    accepted=rows['/alicia_d/accepted_joint_states']
    first_write=min(command_by_stamp)
    before=[r for r in accepted if r['message']['header']['stamp_ns']<first_write]
    assert before and all(q(r['message'])==baseline for r in before)
    transitions=[]
    last=None
    for row in accepted:
        if not 1793786693000000000<=row['bag_stamp_ns']<=1793786695400000000:continue
        value=q(row['message'])
        if value!=last:
            transitions.append(dict(source_stamp_ns=row['message']['header']['stamp_ns'],
                bag_stamp_ns=row['bag_stamp_ns'],serialized_sha256=row['serialized_sha256'],
                positions=value,sdk_codec_counts=words(value),
                after_first_write_ms=(row['message']['header']['stamp_ns']-first_write)/1e6))
            last=value
    assert len(transitions)==4
    final=transitions[-1]['positions']
    assert [a-b for a,b in zip(baseline_words,words(final))]==[0,4,4,0,0,0]
    controller_transitions=[]
    for transition in transitions:
        matching=[row for row in controller if row['message']['header']['stamp_ns']>=transition['source_stamp_ns']
            and row['message']['actual']['positions']==transition['positions']]
        assert matching
        row=min(matching,key=lambda r:r['message']['header']['stamp_ns'])
        controller_transitions.append(dict(accepted=transition,controller=row,
            controller_source_delay_ms=(row['message']['header']['stamp_ns']-transition['source_stamp_ns'])/1e6))
    bracket=[row for row in controller if 1793786695200000000<=row['bag_stamp_ns']<=1793786695400000000]
    assert len(bracket)==10 and all(row['message']['actual']['positions']==final for row in bracket)
    joint_window=[row for row in rows['/joint_states'] if 1793786695200000000<=row['bag_stamp_ns']<=1793786695400000000]
    assert joint_window and all(q(row['message'])==final for row in joint_window)
    config_ref=ref(S/'startup_configuration.json');config=read(config_ref)
    contract_ref=ref(S/'contract.json');contract=read(contract_ref);release=read(contract['release'])
    source_paths=['src/alicia_flexible_grasp_supervisor/scripts/motion_gateway_node.py',
        'src/real-arm/alicia_d_driver/src/alicia_d_hw_interface.cpp',
        'src/real-arm/alicia_d_driver/src/alicia_d_driver_node.cpp',
        'src/real-arm/alicia_d_driver/include/alicia_d_driver/sdk_position_codec.hpp']
    sources={p:ref(W/p) for p in source_paths}
    assert all(v['sha256']==release['source_sha256'][p] for p,v in sources.items())
    value=dict(kind='r4_successful_sdk_reference_versus_measured_sync_audit',
        storage_binding=binding,operator=ref(Path(__file__)),source_payload_index=index_ref,
        source_payloads=index['payloads'],decoder=ref(decoder_path),contract=contract_ref,
        release=contract['release'],production_sources=sources,startup_configuration=config_ref,
        frozen_sync_parameters={k:v for k,v in config['parameters'].items() if k.startswith('/robot/strict_execution_controller_sync')},
        recorded_topic_counts={t:len(rows[t]) for t in sorted(topics)},
        initial_hold=hold,explicit_initial_admission=explicit,
        successful_sdk_reference=dict(count=31,all_same_stamp_pairs=True,all_exact_same_positions=True,
            first=commands[0],last=commands[-1],first_reference=references[0],last_reference=references[-1],
            baseline_positions=baseline,baseline_sdk_codec_counts=baseline_words),
        before_first_write_accepted_count=len(before),before_first_write_all_equal_command=True,
        measured_transitions=controller_transitions,
        prefix_bracket=dict(from_bag_stamp_ns=1793786695200000000,to_bag_stamp_ns=1793786695400000000,
            controller_sample_count=len(bracket),joint_states_sample_count=len(joint_window),
            actual_positions=final,desired_positions=baseline,
            desired_minus_actual_rad=[a-b for a,b in zip(baseline,final)],
            desired_minus_actual_counts=[a-b for a,b in zip(baseline_words,words(final))],
            all_desired_and_actual_constant=True,all_joint_states_equal_actual=True),
        findings=['The initial hold exactly matched pre-command measured feedback.',
            'All 31 successful SDK commands and source-stamp-paired control references retained identical words.',
            'Accepted SDK feedback changed only after the first successful write; JTC actual copied the same named values.',
            'Desired remained fresh, stationary and equal to successful SDK reference; no stale desired or mapping discrepancy is shown.',
            'The original sync contract admits a bounded tracking error, then waits for stationary measured feedback; it does not force encoder equality.',
            'Rebasing desired to the new measured values would request different SDK words; no such command is justified by this evidence.'],
        limitations=['Only recorded published samples are audited; callback object identity and exact callback selection were not recorded.',
            'Counts are reconstructed with the bound SDK codec from published decoded positions, not a claim to newly observed raw serial bytes.',
            'The physical cause of the post-write encoder offset is not identified by these logs.',
            'No reset, handoff change, candidate retry, alternate trajectory or action has been executed.'],
        runtime_queried=False,bag_scanned=False,production_modified=False,motion_commands_sent=False)
    path=OUT/'reference_sync_receipt.json';storage.validate(path,expected=binding)
    raw=(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False)+'\n').encode()
    with path.open('xb') as stream:
        stream.write(raw);stream.flush();os.fsync(stream.fileno())
    assert path.read_bytes()==raw
    print(json.dumps(dict(receipt=ref(path),baseline_words=baseline_words,final_words=words(final),
        controller_transition_delays_ms=[r['controller_source_delay_ms'] for r in controller_transitions]),ensure_ascii=False))


if __name__=='__main__':main()
