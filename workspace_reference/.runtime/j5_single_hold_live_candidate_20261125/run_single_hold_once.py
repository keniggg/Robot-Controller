"""Record one requested native-driver trial and the ordinary hold on each side."""
import collections
import json
import math
from pathlib import Path
import re
import threading
import time

import rosgraph
import rospy
from actionlib_msgs.msg import GoalStatusArray
from alicia_flexible_grasp_supervisor.msg import GraspState
from diagnostic_msgs.msg import DiagnosticArray
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Header, String
from std_srvs.srv import Trigger

from switch_isolated_driver import CANDIDATE, DRIVER, FLAG, OUTPUT, driver, idle_and_confirmed, save, sha


HASH = 'fbb7eaaa54c620c4ac15ca001cb8a9aa0a5b180c230b89051e600dbcf614aa6b'
NAMES = tuple('Joint%d' % i for i in range(1, 7))
QUANTUM = 2 * math.pi / 4096
START = DRIVER + '/start_isolated_single_hold_trial'
STATUS = DRIVER + '/read_isolated_single_hold_trial'


def axis_words(msg):
    pose = dict(zip(msg.name, msg.position))
    return tuple(round(pose[name]/QUANTUM+2048) for name in NAMES)


def raw_words(msg):
    if msg.header.frame_id != 'sdk_serial_rx':
        return None
    for status in msg.status:
        fields = {field.key:field.value for field in status.values
                  if field.key in ('command_function_hex','payload_hex')}
        if fields.get('command_function_hex') == '06 00' and 'payload_hex' in fields:
            payload = bytes.fromhex(fields['payload_hex'])
            if len(payload) in (12, 15):
                return tuple(int.from_bytes(payload[i:i+2], 'little') for i in range(0, 12, 2))
    return None


def time_rows(rows, first, last):
    return [row for row in rows if first <= row['source_stamp_ns'] < last]


def span_counts(rows):
    return [max(column)-min(column) for column in zip(*(row['value'] for row in rows))]


def verify_readback(rows, state, original_epoch):
    initial = int(re.search(r'write_stamp_ns=(\d+)', state).group(1))
    assert initial > 0, 'driver has no successful one-shot position write'
    position = rows['tx']
    computed = next(row for row in position if row['source_stamp_ns'] == initial)
    restored = next(row for row in position if row['source_stamp_ns'] > initial)
    resumed = restored['source_stamp_ns']
    after = time_rows(rows['accepted'],initial,resumed)
    assert after, 'no received encoder samples in the physical window'
    before_tx = time_rows(position,initial-1_000_000_000,initial)
    before = time_rows(rows['accepted'],initial-1_000_000_000,initial)
    same = all(row['value']==computed['value'] for row in before_tx+[restored])
    count_between = len(time_rows(position,initial,resumed))
    raw = time_rows(rows['raw'],initial-1_000_000,resumed)
    pairs = sum(len([row for row in raw if row['value']==entry['value'] and
                         0 <= entry['source_stamp_ns']-row['source_stamp_ns'] <= 1_000_000])==1 for entry in after)
    evidence = dict(
        initial_write_ns=initial, resumption_write_ns=resumed, position_write_count=count_between,
        observed_single_write_interval_sec=(resumed-initial)/1e9, unchanged_six_axis_sdk_target=same,
        target_words=computed['value'], repeated_baseline_writes=len(before_tx), baseline_samples=len(before),
        baseline_peak_to_peak_counts=span_counts(before), encoder_samples=len(after), matched_raw_pairs=pairs,
        observed_peak_to_peak_counts=span_counts(after), control_epoch_ns=original_epoch,
        independent_encoder_span_sec=(after[-1]['source_stamp_ns']-after[0]['source_stamp_ns'])/1e9)
    evidence['historical_gate_met'] = (
        .99 <= evidence['observed_single_write_interval_sec'] <= 1.25
        and count_between == 1 and same and len(before_tx) >= 3 and len(before) >= 8
        and len(after) >= 8 and pairs == len(after)
        and evidence['independent_encoder_span_sec'] >= .8
        and max(evidence['baseline_peak_to_peak_counts']) <= 1
        and max(evidence['observed_peak_to_peak_counts']) <= 1)
    return evidence


def run():
    if not __debug__:
        raise RuntimeError('assertions must be enabled')
    out = OUTPUT/'experiment'
    assert not out.exists() and sha(CANDIDATE)==HASH
    rospy.init_node('record_isolated_single_hold_once', anonymous=True, disable_rosout=True)
    master=rosgraph.Master(rospy.get_name())
    assert dict(master.getSystemState()[2]).get(START)==[DRIVER]
    assert dict(master.getSystemState()[2]).get(STATUS)==[DRIVER]
    expected = json.loads((OUTPUT/'candidate-driver/RESULT.json').read_bytes())
    pid, uri, _ = driver(master)
    assert pid==expected['pid'] and Path('/proc',str(pid),'exe').resolve(strict=True)==CANDIDATE
    assert rospy.get_param(FLAG) is True
    epoch=idle_and_confirmed()
    receipt=dict(pid=pid, epoch_ns=epoch, command_generated_by_observer=False, trial_service_calls=0,
                 support_confirmed_by_operator=True)
    samples=collections.defaultdict(list)
    lock=threading.Lock()
    def recv(key, owner, msg, decode):
        if msg._connection_header.get('callerid')!=owner: return
        value=decode(msg)
        if value is None:return
        now=time.monotonic_ns()
        stamp=msg.header.stamp.to_nsec() if hasattr(msg,'header') else None
        if isinstance(msg, Header): stamp=msg.stamp.to_nsec()
        with lock:
            samples[key].append(dict(value=value, received_mono_ns=now, source_stamp_ns=stamp))
    spec = (
       ('tx','/alicia_d/sdk_command',JointState,DRIVER,axis_words),
       ('accepted','/alicia_d/accepted_joint_states',JointState,DRIVER,axis_words),
       ('raw','/alicia_d/sdk_diagnostics',DiagnosticArray,DRIVER,raw_words),
       ('epoch','/alicia_d/control_reference_epoch',Header,DRIVER,lambda m:m.stamp.to_nsec()),
       ('mode','/gui/joint_direct_mode',Bool,'/alicia_supervisor_gui',lambda m:m.data),
       ('task','/grasp/state',GraspState,'/grasp_task_node',lambda m:m.active),
    )
    subs=[rospy.Subscriber(topic,cls,lambda m,k=key,s=source,f=parser:recv(k,s,m,f),queue_size=100)
         for key,topic,cls,source,parser in spec]
    time.sleep(1.25)
    with lock:
        initial_encoders=list(samples['accepted'])
        initial_writes=list(samples['tx'])
    assert len(initial_encoders)>=8 and max(span_counts(initial_encoders))<=1, 'arm is not stationary before test'
    assert len(initial_writes)>=3 and len({row['value'] for row in initial_writes})==1, 'one stable commanded target required'
    assert driver(master)[:2]==(pid,uri) and idle_and_confirmed()==epoch
    out.mkdir(exist_ok=False)
    try:
        receipt['trial_service_calls']=1
        begin=rospy.ServiceProxy(START,Trigger)()
        receipt['start_reply']=begin.message
        if not begin.success:
            raise RuntimeError('trial request rejected by the existing driver guards')
        time.sleep(1.55)
        status=rospy.ServiceProxy(STATUS,Trigger)()
        receipt['native_status_message']=status.message
        receipt['native_passed']=status.success
        time.sleep(.25)
        if not status.success:
            raise RuntimeError('native short-hold observation did not pass')
        with lock:
            captured={name:list(rows) for name,rows in samples.items()}
        assert {row['value'] for row in captured['epoch']}=={epoch}
        assert {row['value'] for row in captured['mode']}=={True}
        assert {row['value'] for row in captured['task']}=={False}
        receipt['evidence']=verify_readback(captured, status.message,epoch)
        receipt['pass']=receipt['evidence']['historical_gate_met']
    except Exception as exc:
        receipt['pass']=False
        receipt['error']=f'{type(exc).__name__}: {exc}'
    finally:
        with lock:
            saved={name:list(rows) for name,rows in samples.items()}
        save(out/'CAPTURE.json',saved)
        save(out/'RESULT.json',receipt)
        print(json.dumps(receipt,ensure_ascii=False),flush=True)


if __name__=='__main__':
    run()
