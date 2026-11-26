"""Bounded, subscriber-only timing evidence; no controller client or publisher."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import threading
import time

import rospy
from sensor_msgs.msg import JointState
from std_msgs.msg import String

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--out', type=Path, required=True)
parser.add_argument('--seconds', type=float, default=60.)
parser.add_argument('--stop-file', type=Path)
args = parser.parse_args()
assert 0 < args.seconds <= 600
parent = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance')
assert args.out.is_absolute() and args.out.resolve().parent.parent == parent
assert subprocess.check_output(['findmnt','-n','-T',str(parent),'-o','UUID,FSTYPE'], text=True).split() == ['32eb02e3-31f1-42c4-9b1a-6af81f5751e3','ext4']
args.out.mkdir()
(args.out/'ros').mkdir()
os.environ['ROS_LOG_DIR'] = str(args.out/'ros')
lock = threading.Lock()
messages, samples, errors = [], [], []
overflow = [False]
capacity = 60000

def receive(topic, msg):
    mono = time.monotonic_ns()
    wall = time.time_ns()
    row = dict(topic=topic, receipt_monotonic_ns=mono, receipt_wall_ns=wall)
    try:
        if hasattr(msg, 'header'):
            row.update(stamp_ns=msg.header.stamp.to_nsec(), seq=msg.header.seq,
                       frame_id=msg.header.frame_id, position=list(msg.position))
        elif topic == '/charuco/quality':
            q = json.loads(msg.data)
            row.update(stamp_ns=q.get('source_stamp_ns'), pose_ok=q.get('pose_ok'))
        else:
            row['value'] = msg.data
        row['caller_id'] = getattr(msg, '_connection_header', {}).get('callerid')
        with lock:
            if len(messages) < capacity:
                messages.append(row)
            else:
                overflow[0] = True
    except Exception as exc:
        with lock:
            if len(errors) < 100:
                errors.append(dict(monotonic_ns=mono, topic=topic, error=repr(exc)))

def os_sample():
    row = dict(monotonic_ns=time.monotonic_ns(), wall_ns=time.time_ns())
    row['vmstat'] = {k:int(v) for k,v in (line.split() for line in Path('/proc/vmstat').read_text().splitlines())
                     if k in ('pswpin','pswpout','pgmajfault','oom_kill')}
    row['cpu_ticks'] = [int(x) for x in Path('/proc/stat').read_text().splitlines()[0].split()[1:]]
    row['pressure'] = {k:Path('/proc/pressure', k).read_text().strip() for k in ('cpu','memory','io')}
    row['processes'] = {}
    for pid, label in ((15619,'driver'),(15632,'camera'),(16793,'board_tracker'),(15666,'gui')):
        try:
            stat = Path('/proc',str(pid),'stat').read_text().rsplit(')',1)[1].split()
            row['processes'][label] = dict(pid=pid,state=stat[0],minor_faults=int(stat[7]),
                major_faults=int(stat[9]),user_ticks=int(stat[11]),system_ticks=int(stat[12]),
                threads=int(stat[17]),start_ticks=int(stat[19]),rss_pages=int(stat[21]))
            if label == 'driver':
                thread_rows = {}
                for task_path in Path('/proc',str(pid),'task').iterdir():
                    try:
                        values = task_path.joinpath('stat').read_text().rsplit(')',1)[1].split()
                        thread_rows[task_path.name] = dict(state=values[0],
                            schedstat=[int(v) for v in task_path.joinpath('schedstat').read_text().split()],
                            wchan=task_path.joinpath('wchan').read_text().strip())
                    except (OSError, ValueError, IndexError) as exc:
                        thread_rows[task_path.name] = dict(error=repr(exc))
                row['driver_threads'] = thread_rows
        except (OSError, ValueError, IndexError) as exc:
            row['processes'][label] = dict(pid=pid, error=repr(exc))
    return row

rospy.init_node('gen5_passive_timing', anonymous=True, disable_signals=True)
topics = [(name, JointState) for name in ('/alicia_d/accepted_joint_states',
          '/alicia_d/control_reference','/alicia_d/sdk_command')]
topics += [(name, String) for name in ('/alicia_d/actuation_status','/charuco/quality')]
subs = [rospy.Subscriber(name, cls, lambda msg, name=name:receive(name,msg),
                        queue_size=100, tcp_nodelay=True) for name, cls in topics]
start_mono, start_wall = time.monotonic_ns(), time.time_ns()
deadline = start_mono + round(args.seconds*1e9)
next_sample = start_mono
failure = None
try:
    while time.monotonic_ns() < deadline and not rospy.is_shutdown() and not (args.stop_file and args.stop_file.exists()):
        sample = os_sample()
        sample['scheduled_monotonic_ns'] = next_sample
        samples.append(sample)
        next_sample += 100_000_000
        now = time.monotonic_ns()
        if now > next_sample:
            next_sample = now + 100_000_000
        time.sleep(max(0,(next_sample-time.monotonic_ns())/1e9))
except BaseException as exc:
    failure = repr(exc)
    raise
finally:
    for sub in subs:
        sub.unregister()
    end_mono, end_wall = time.monotonic_ns(), time.time_ns()
    with lock:
        frozen = sorted(messages, key=lambda r:r['receipt_monotonic_ns'])
    summary = dict(subscriber_only=True, motion_commands=0, capacity=capacity,
                   overflow=overflow[0], errors=errors, failure=failure,
                   start_monotonic_ns=start_mono,end_monotonic_ns=end_mono,
                   start_wall_ns=start_wall,end_wall_ns=end_wall, topics={})
    for name, _ in topics:
        rows = [r for r in frozen if r['topic'] == name]
        pairs = list(zip(rows,rows[1:]))
        largest = sorted(pairs,key=lambda p:p[1]['receipt_monotonic_ns']-p[0]['receipt_monotonic_ns'],reverse=True)[:5]
        summary['topics'][name] = dict(count=len(rows), largest_gaps=[dict(
            receipt_gap_ms=(b['receipt_monotonic_ns']-a['receipt_monotonic_ns'])/1e6,
            source_gap_ms=(b['stamp_ns']-a['stamp_ns'])/1e6 if a.get('stamp_ns') is not None and b.get('stamp_ns') is not None else None,
            before=a,after=b) for a,b in largest])
    summary['timer_max_interval_ms'] = max((b['monotonic_ns']-a['monotonic_ns'])/1e6 for a,b in zip(samples,samples[1:]))
    summary['vmstat_delta'] = {k:samples[-1]['vmstat'][k]-samples[0]['vmstat'][k] for k in samples[0]['vmstat']}
    summary['wall_minus_mono_delta_ms'] = ((end_wall-start_wall)-(end_mono-start_mono))/1e6
    for name, rows in (('messages.jsonl',frozen),('os_samples.jsonl',samples)):
        with (args.out/name).open('x') as f:
            f.writelines(json.dumps(r,separators=(',',':'))+'\n' for r in rows)
    (args.out/'summary.json').write_text(json.dumps(summary,indent=2))
    (args.out/'source.py').write_bytes(Path(__file__).read_bytes())
    checks = {p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in args.out.iterdir() if p.is_file()}
    (args.out/'sha256.json').write_text(json.dumps(checks,indent=2))
    print(json.dumps({k:v for k,v in summary.items() if k!='topics'}))
    for name, value in summary['topics'].items():
        print(name,value['count'], 'max gap ms',value['largest_gaps'][0]['receipt_gap_ms'] if value['largest_gaps'] else None)
