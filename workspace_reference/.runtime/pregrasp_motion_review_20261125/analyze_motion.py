"""Offline analysis of recorded position commands and SDK encoder words."""
import json
from pathlib import Path

import numpy as np
import rosbag
import rospy

ROOT = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/grasp_records')
RECORD = ROOT / '20261125T031238.549659Z_0a4bc9012ba74fca9777e635109baada'
T0 = 1795576468.268287420
RESULT = 1795576580.668782949
FAULT = 1795576580.690738651
STEP = 2 * np.pi / 4096
CONTROLLER = '/alicia_controller/state'
COMMAND = '/alicia_d/sdk_command'
MEASURED = '/alicia_d/accepted_joint_states'
RAW = '/alicia_d/sdk_diagnostics'
DRIVER = '/alicia_d/physical_reference_state'
TOPICS = (CONTROLLER, COMMAND, MEASURED, RAW, DRIVER, '/gui/joint_direct_mode')
OUT = Path(__file__).resolve().parent


def words(positions):
    return np.rint(np.asarray(positions[:6]) / STEP).astype(int) + 2048


samples = {topic: [] for topic in TOPICS}
with rosbag.Bag(str(RECORD / 'keyframes.bag'), 'r') as bag:
    for topic, msg, stamp in bag.read_messages(topics=TOPICS,
            start_time=rospy.Time.from_sec(T0 - 1), end_time=rospy.Time.from_sec(RESULT + 4)):
        ns = stamp.to_nsec()
        if topic == RAW:
            for status in msg.status:
                data = {entry.key: entry.value for entry in status.values
                        if entry.key in ('command_function_hex', 'payload_hex', 'joint_evidence')}
                if data.get('command_function_hex') == '06 00' and 'payload_hex' in data:
                    payload = bytes.fromhex(data['payload_hex'])
                    if len(payload) >= 12:
                        samples[topic].append((ns, [int.from_bytes(payload[i:i+2], 'little')
                                                   for i in range(0, 12, 2)]))
        elif topic == CONTROLLER:
            assert list(msg.joint_names) == ['Joint%d' % i for i in range(1, 7)]
            samples[topic].append((ns, list(msg.desired.positions)))
        elif topic in (COMMAND, MEASURED):
            assert list(msg.name[:6]) == ['Joint%d' % i for i in range(1, 7)]
            samples[topic].append((ns, words(msg.position).tolist()))
        elif topic == DRIVER:
            samples[topic].append((ns, [msg.phase, msg.code, msg.last_command_sequence]))
        else:
            samples[topic].append((ns, msg.data))


def array(topic):
    rows = samples[topic]
    return np.array([t * 1e-9 for t, _ in rows]) - T0, np.array([q for _, q in rows])


ct, cq = array(COMMAND)
rt, rq = array(RAW)
mt, mq = array(MEASURED)
st, sq = array(CONTROLLER)
near = (rt >= 0) & (rt < RESULT - T0)
result_time = RESULT - T0
# Choose a fixed host-time bin width before comparing counts. Each bin uses
# only transmitted and raw samples inside it, with no interpolated reversals.
bins = []
for start in np.arange(0, result_time, 1.0):
    end = min(start + 1, result_time)
    sent = cq[(ct >= start) & (ct < end)]
    raw = rq[(rt >= start) & (rt < end)]
    if len(sent) < 2 or len(raw) < 6:
        continue
    for j in range(6):
        ds = np.diff(sent[:, j])
        dr = np.diff(raw[:, j])
        dr = dr[dr != 0]
        turns = int(np.count_nonzero(np.diff(np.sign(dr)))) if len(dr) > 1 else 0
        if (not (np.any(ds < 0) and np.any(ds > 0))) and turns >= 2:
            bins.append(dict(start_sec=float(start), end_sec=float(end), joint=j + 1,
                sent_count_range=[int(sent[:, j].min()), int(sent[:, j].max())],
                raw_count_range=[int(raw[:, j].min()), int(raw[:, j].max())],
                raw_reversals=turns, raw_counts=raw[:, j].tolist(), sent_rows=len(sent)))

end_rows = {}
for label, start, stop in [('last_2s_before_result', result_time - 2, result_time),
                           ('last_0p5s_before_result', result_time - .5, result_time),
                           ('first_0p7s_after_result', result_time, result_time + .7)]:
    subset = {}
    for topic, t, q in ((COMMAND, ct, cq), (RAW, rt, rq), (MEASURED, mt, mq)):
        values = q[(t >= start) & (t < stop)]
        subset[topic] = dict(samples=len(values), peak_to_peak_counts=np.ptp(values, axis=0).tolist()
                             if len(values) else [], rows=values.tolist())
    end_rows[label] = subset

magnitude = lambda row: row['raw_count_range'][1] - row['raw_count_range'][0]
bins.sort(key=magnitude, reverse=True)
raw_following_error = rq[near] - cq[np.clip(np.searchsorted(ct, rt[near], side='right') - 1, 0, len(cq)-1)]
report = dict(record=str(RECORD), near_pregrasp_bag_start_ns=1795576468268287420,
    duration_sec=result_time, samples={topic: len(v) for topic, v in samples.items()},
    quantization_deg=360 / 4096, raw_vs_last_host_tx_abs_median_deg=(np.median(
        np.abs(raw_following_error), axis=0) * 360 / 4096).tolist(),
    monotone_tx_reversals=bins, end_windows=end_rows,
    manual_transitions=samples['/gui/joint_direct_mode'],
    reference_fault_first=[row for row in samples[DRIVER] if row[1][1] == 'REFERENCE_IDLE_COMMAND_CHANGED'][:1],
    clock_limit='Bag arrival times, not synchronized MCU samples. Raw encoder words do not measure tool deflection.')
(OUT / 'motion_analysis.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
np.savez_compressed(OUT / 'motion_samples.npz', command_t=ct, command_q=cq, raw_t=rt, raw_q=rq,
    measured_t=mt, measured_q=mq, controller_t=st, controller_q=sq)
print(json.dumps({k: v for k, v in report.items() if k not in ('monotone_tx_reversals', 'end_windows')}, ensure_ascii=False))
print('TOP_WINDOWS', bins[:6])
print('END', {k: {t: (v['samples'], v['peak_to_peak_counts']) for t,v in row.items()} for k,row in end_rows.items()})
