"""Compare shared six arm joints, allowing the documented reference gripper field."""
import hashlib
import json
from pathlib import Path
import sys
from collections import Counter
import rosbag

record=Path(sys.argv[1]);output=Path(sys.argv[2]);assert not output.exists()
assert json.loads((record/'recorder_outcome.json').read_text())['bag_closed'] is True
names=tuple('Joint%d'%i for i in range(1,7));rows={k:[] for k in ['/alicia_d/sdk_command','/alicia_d/control_reference']}
with rosbag.Bag(str(record/'keyframes.bag'),'r') as bag:
    for topic,m,t in bag.read_messages(topics=list(rows)):
        mapping=dict(zip(m.name,m.position));assert all(n in mapping for n in names)
        rows[topic].append((m.header.stamp.to_nsec(),tuple(mapping[n] for n in names),tuple(m.name)))
sdk=Counter((stamp,q) for stamp,q,_ in rows['/alicia_d/sdk_command'])
reference=Counter((stamp,q) for stamp,q,_ in rows['/alicia_d/control_reference'])
d=dict(schema=1,diagnostic_only=True,execution_authorized=False,
    rationale='control_reference adds right_finger to the six SDK arm joints; compare same committed stamp and shared arm joints.',
    original_full_name_multiset_false_is_expected=True,
    sdk_count=sum(sdk.values()),reference_count=sum(reference.values()),
    same_commit_stamp_and_six_arm_positions_multisets_identical=sdk==reference,
    sdk_without_matching_reference=sum((sdk-reference).values()),reference_without_matching_sdk=sum((reference-sdk).values()),
    topic_name_sets={k:[list(n) for n in sorted(set(row[2] for row in v))] for k,v in rows.items()},
    script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
output.write_text(json.dumps(d,sort_keys=True,indent=2)+'\n')
print(json.dumps(d,sort_keys=True));print('OUTPUT_SHA256',hashlib.sha256(output.read_bytes()).hexdigest())
