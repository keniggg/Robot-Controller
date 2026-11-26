"""One immutable closed-bag boundary extraction; no ROS or device imports."""
from pathlib import Path
from collections import Counter
import hashlib
import importlib.util
import io
import json
import os
import resource
import struct
import sys
import time

W = Path(__file__).resolve().parents[2]
B = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
M = B/'maintenance/r27_observation_planning_20261102'
P = M/'planar_target_attempt_20261104_r1/history'
R = B/'grasp_records/20261104T012909.414733Z_571ce921c50141b1b6edc89db9c0b2f8'
sys.path.insert(0, str(W/'tools'))
from experiment_storage import select

def sha(path):
    value = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(8*1024*1024), b''): value.update(block)
    return value.hexdigest()

def ref(path): return dict(path=str(path), sha256=sha(path))

began = time.monotonic()
manifest_ref = dict(path=str(R/'manifest.json'), sha256='d488f0c32c5283388eb7516c552aab51a0341d5e06a84ee64498dc879e750c84')
assert ref(R/'manifest.json') == manifest_ref
manifest = json.loads((R/'manifest.json').read_bytes())
assert manifest['state'] == 'complete' and manifest['recorder_closed'] is True and manifest['result'] == 'failure'
storage = select('ssd')
binding = storage.validate(P, expected=manifest['metadata']['storage'])
bag = R/'keyframes.bag'; bag_ref = ref(bag)
entry = next(row for row in manifest['files'] if row['path'] == 'keyframes.bag')
assert bag_ref['sha256'] == entry['sha256'] == '4f88d5dfa74059cb3e582006b699e944b16abc4fd1a61425bb8ed8af89991737'
before = bag.stat(); assert before.st_size == entry['size_bytes']
reader_path = M/'timing_fix_independent_review_20261103_r1/audit_recorded_attempt_r4.py'
reader_ref = ref(reader_path)
spec = importlib.util.spec_from_file_location('_planar_closed_bag_reader', reader_path)
reader = importlib.util.module_from_spec(spec)
exec(compile(reader_path.read_bytes(), str(reader_path), 'exec'), reader.__dict__)
connections, counts, last_task, raw_task_sha, last_bag_stamp, task_connection = {}, Counter(), None, None, None, None
chunk_count = 0

def connection(header, raw):
    fields = reader.fields(raw)
    connections[struct.unpack('<I', header['conn'])[0]] = dict(topic=header['topic'].decode(),
        type=fields['type'].decode(), md5sum=fields['md5sum'].decode(),
        callerid=fields.get('callerid', b'').decode(), callerid_available='callerid' in fields)

with bag.open('rb') as stream:
    assert stream.readline() == b'#ROSBAG V2.0\n'
    for header, raw in reader.records(stream):
        if header['op'][0] == 7: connection(header, raw)
        if header['op'][0] != 5: continue
        assert header['compression'] == b'lz4'
        chunk = reader.lz4.frame.decompress(raw)
        assert len(chunk) == struct.unpack('<I', header['size'])[0]
        chunk_count += 1
        for subheader, message in reader.records(io.BytesIO(chunk)):
            if subheader['op'][0] == 7: connection(subheader, message); continue
            if subheader['op'][0] != 2: continue
            conn = connections[struct.unpack('<I', subheader['conn'])[0]]
            topic = conn['topic']; counts[topic] += 1
            if topic != '/grasp/state': continue
            assert conn['type'] == 'alicia_flexible_grasp_supervisor/GraspState' and conn['md5sum'] == 'c85c0a7de717463c53d5cec2b43693e8'
            decoded = reader.Reader(message); hd = decoded.header()
            last_task = dict(state=decoded.string(), stage=decoded.number('i'), active=bool(decoded.number('B')),
                success=bool(decoded.number('B')), message=decoded.string(), stamp_ns=hd['stamp_ns'])
            decoded.done(); raw_task_sha = hashlib.sha256(message).hexdigest()
            secs, nsecs = struct.unpack('<II', subheader['time']); last_bag_stamp = secs*1000000000+nsecs
            task_connection = dict(conn)

hand_goal = '/hand_controller/follow_joint_trajectory/goal'
hand_result = '/hand_controller/follow_joint_trajectory/result'
assert counts[hand_goal] == counts[hand_result] == 0
assert last_task and last_task['state'] == 'FAILED' and last_task['stage'] == 7 and last_task['active'] is False and last_task['success'] is False
history_ref = ref(P/'recorded_typed_transitions.json')
assert history_ref['sha256'] == '9c626e6e6fe4d1ba4718d44d393849ed398883ce8d9038eae8030072c083d920'
history = json.loads((P/'recorded_typed_transitions.json').read_bytes())
archived = [row for row in history['other_selected_events'] if row['topic'] == '/grasp/state'][-1]
expected = dict(archived['message']); expected['stamp_ns'] = expected.pop('header')['stamp']
assert last_task == expected and last_bag_stamp == archived['bag_ns']
after = bag.stat()
assert (before.st_dev,before.st_ino,before.st_size,before.st_mtime_ns) == (after.st_dev,after.st_ino,after.st_size,after.st_mtime_ns)
assert ref(R/'manifest.json') == manifest_ref and ref(reader_path) == reader_ref
storage.validate(P, expected=binding)
out = P/'recorded_failed_task_boundary.json'
value = dict(schema=1, passed=True, last_task=last_task, hand_goal_count=counts[hand_goal], hand_result_count=counts[hand_result],
    source_manifest=manifest_ref, source_bag=bag_ref, source_record_unchanged=True, source_result_preserved='failure',
    last_task_serialized_sha256=raw_task_sha, last_task_bag_stamp_ns=last_bag_stamp, recorded_task_connection=task_connection,
    task_message_count=counts['/grasp/state'], full_bag_message_count=sum(counts.values()), validated_lz4_chunk_count=chunk_count,
    complete_message_scan=True, history_crosscheck=history_ref, extraction_source=ref(Path(__file__)), reader_source=reader_ref,
    storage_binding=binding, runtime_queries=False, current_readiness_claimed=False, physical_grasp_verified=False,
    interpretation='Exact closed-record failed-before-close boundary; current message must be independently matched by root. No permission for arbitrary failed or held tasks.',
    elapsed_sec=time.monotonic()-began, cpu_affinity=sorted(os.sched_getaffinity(0)), peak_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
raw = (json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False)+'\n').encode()
with out.open('xb') as stream: stream.write(raw); stream.flush(); os.fsync(stream.fileno())
assert out.read_bytes() == raw
print(json.dumps(dict(result=ref(out), last_task=last_task, hand_goal_count=counts[hand_goal], hand_result_count=counts[hand_result], elapsed_sec=value['elapsed_sec']), ensure_ascii=False))
