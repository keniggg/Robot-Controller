"""Extract the J4 transient from the sealed preflight failure record."""
from collections import Counter
import json
from pathlib import Path
import socket
import struct
import sys

import rosbag


def offline(*_args, **_kwargs):
    raise RuntimeError('archive replay cannot connect')


socket.socket.connect = offline
socket.socket.connect_ex = offline
record, out = map(Path,sys.argv[1:])
assert json.loads((record/'recorder_outcome.json').read_text())['bag_closed']
raw=[]; accepted=[]; commands=[]; preflight=[]; gui=[]
topics=('/alicia_d/sdk_diagnostics','/alicia_d/accepted_joint_states','/alicia_d/sdk_command',
        '/grasp_mode/initial_preflight_attempt','/gui/joint_direct_mode')
names=[f'Joint{i}' for i in range(1,7)]
with rosbag.Bag(str(record/'keyframes.bag')) as bag:
    for topic,m,receipt in bag.read_messages(topics=topics):
        if topic.endswith('sdk_diagnostics'):
            for item in m.status:
                if item.name!='alicia_d/sdk_raw_frame':
                    continue
                fields={v.key:v.value for v in item.values if v.key in ('payload_hex','transport','joint_evidence')}
                if fields.get('joint_evidence')=='raw_before_acceptance_filter':
                    fields['payload_hex']=fields['payload_hex'].split()[:14]
                    words=struct.unpack('<7H',bytes.fromhex(' '.join(fields['payload_hex'])))
                    raw.append(dict(stamp_ns=m.header.stamp.to_nsec(),seq=m.header.seq,joint_words=list(words[:6]),transport=fields['transport']))
        elif topic.endswith('joint_states') or topic.endswith('sdk_command'):
            by_name=dict(zip(m.name,m.position))
            if all(k in by_name for k in names):
                row=dict(stamp_ns=m.header.stamp.to_nsec(),positions_rad=[by_name[k] for k in names])
                (commands if topic.endswith('sdk_command') else accepted).append(row)
        elif topic.endswith('initial_preflight_attempt'):
            preflight.append(json.loads(m.data))
        else:
            gui.append(dict(stamp_ns=receipt.to_nsec(),manual=m.data))
failure=next(row for row in preflight if 'measured_pose_changed' in row['disqualifications'])
event=next(row for row in accepted if failure['started_ns']<=row['stamp_ns']<=failure['ended_ns']
           and abs(row['positions_rad'][3]-failure['entry_q_rad'][3])>.004)
target=next(i for i,r in enumerate(raw) if 0<event['stamp_ns']-r['stamp_ns']<100_000)
around=raw[target-1:target+4]
assert [r['joint_words'][3] for r in around]==[1976,1980,1975,1977,1976]
unique_commands={tuple(row['positions_rad']) for row in commands}
assert len(unique_commands)==1
result=dict(record=str(record),preflight=failure,accepted_feedback_at_rejection=event,
    sdk_command_count=len(commands),distinct_sdk_targets=len(unique_commands),raw_window=around,
    j4_raw_counts=dict(Counter(row['joint_words'][3] for row in raw)),
    raw_to_accepted_ns=event['stamp_ns']-raw[target]['stamp_ns'],gui=gui,
    caveat='An independent physical position sensor is absent. A CRC-valid serial sample is not proof that the shaft moved.')
out.write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps({k:result[k] for k in ('sdk_command_count','distinct_sdk_targets','raw_to_accepted_ns','j4_raw_counts')}))
