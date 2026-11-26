"""Offline tie of SDK CRC packets, accepted encoders, writes and settle events."""
from pathlib import Path
from collections import Counter
from bisect import bisect_right
import csv
import hashlib
import json
import math
import re
import struct

import rosbag


HERE = Path(__file__).resolve().parent
RUN = '20261124T070837.039727Z_84bbbd4570ae41a4a78f76cc45b73162'
BAG = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/grasp_records') / RUN / 'keyframes.bag'
MOTION = json.loads((HERE.parent/'station_motion.json').read_text())
START = next(a['stamp_ns'] for a in MOTION['action_events'] if a['kind']=='result')
QUALIFIED = next(s['stamp_ns'] for s in MOTION['task_stages'] if s['text'].startswith('qualified observation station'))
FAILED = next(s['stamp_ns'] for s in MOTION['task_stages'] if s['state']=='FAILED')
NAMES = ['Joint%d'%i for i in range(1,7)]
TICK_DEG = 360./4096.
topics = ['/alicia_d/sdk_diagnostics','/alicia_d/sdk_command','/alicia_d/accepted_joint_states',
          '/alicia_controller/state','/rosout_agg','/joint_commands',
          '/alicia_controller/follow_joint_trajectory/goal']
raw, enc, sent, ctrl = [], [], [], []
near_controller, upstream, goal_tolerances, all_velocity = [], [], [], set()
events, types = [], Counter()
def counts(msg):
    return tuple(round((math.degrees(msg.position[msg.name.index(n)])+180.)/TICK_DEG) for n in NAMES)
def relative(t):
    return (t-START)*1e-9
with rosbag.Bag(str(BAG)) as b:
    for topic, m, _ in b.read_messages(topics=topics):
        t = m.header.stamp.to_nsec()
        if topic == topics[0]:
            for s in m.status:
                fields = {kv.key:kv.value for kv in s.values}
                cf = fields.get('command_function_hex')
                types[cf] += 1
                if cf=='06 00':
                    # Read just the six position words.
                    payload=bytes.fromhex(fields['payload_hex'])
                    raw.append((t,struct.unpack_from('<6H',payload),m.header.seq))
        elif topic in topics[1:3]:
            array = sent if topic==topics[1] else enc
            array.append((t,counts(m),m.header.seq,len(m.velocity),m.header.frame_id))
        elif topic==topics[3]:
            idx=m.joint_names.index('Joint5')
            ctrl.append((t,m.desired.positions[idx],m.actual.positions[idx]))
            all_velocity.add(tuple(m.actual.velocities))
            if -.12<relative(t)<.12:
                near_controller.append(dict(stamp_ns=t,time_s=relative(t),
                    position_error_rad=list(m.error.positions), reported_actual_velocity_rad_s=list(m.actual.velocities),
                    desired_velocity_rad_s=list(m.desired.velocities)))
        elif topic==topics[5]:
            if -3<relative(t)<1:
                upstream.append(dict(stamp_ns=t,time_s=relative(t),seq=m.header.seq,
                    source=m.header.frame_id,J5_deg=math.degrees(m.position[m.name.index('Joint5')])))
        elif topic==topics[6]:
            goal_tolerances.append(dict(goal_id=m.goal_id.id,goal_time_tolerance_s=m.goal.goal_time_tolerance.to_sec(),
                per_axis=[dict(name=v.name,position_rad=v.position,velocity_rad_s=v.velocity) for v in m.goal.goal_tolerance]))
        elif topic==topics[4] and -6<relative(t)<25:
            text = m.msg
            if (m.name=='/grasp_task_node' and 'Grasp motion settled after' in text
                or m.name=='/alicia_d_driver_node' and 'Suppressing /joint_states heartbeat:' in text):
                events.append(dict(relative_s=relative(t),text=text,stamp_ns=t))
            if m.name=='/grasp_task_node' and 'Observation endpoint compensation completed:' in text:
                e=json.loads(text.split(': ',1)[1])
                events.append(dict(relative_s=relative(t),physical_motion_submitted=e['physical_motion_submitted'],
                            label=e['code'],stamp_ns=t))
            if m.name=='/alicia_d_driver_node' and text.startswith('Streaming SDK command'):
                match=re.search(r'crc=(0x[0-9A-Fa-f]+)',text)
                if match:events.append(dict(relative_s=relative(t),stamp_ns=t,
                   message='successful transmitted command CRC sampled by throttled log',
                   crc=match.group(1),write_success='(ok)' in text))
for rows in (raw,enc,sent,ctrl):
    rows.sort(key=lambda row:row[0])
raw_stamps=[s[0] for s in raw]
enc_in_range=[row for row in enc if START <= row[0] < QUALIFIED]
rows=[]
for t,words,seq,_,_ in enc_in_range:
    idx=bisect_right(raw_stamps,t)-1
    rt,rw,rseq=raw[idx]
    rows.append(dict(accepted_ns=t,relative_to_action_result_s=relative(t),
        accepted_seq=seq,raw_receive_ns=rt,raw_seq=rseq,
        matching_six_words=(rw==words),raw_to_accepted_us=(t-rt)/1000.,
        J5_raw_word=rw[4],J5_accepted_word=words[4],
        J5_deg=(words[4]-2048)*TICK_DEG))
with (HERE/'raw_accepted_station.csv').open('w',newline='') as f:
    w=csv.DictWriter(f,fieldnames=rows[0].keys())
    w.writeheader()
    w.writerows(rows)
def window(rows,lo,hi):return [r for r in rows if lo<=r[0]<hi]
def gaps(rows,lo,hi):
    return [dict(start_s=relative(a[0]),end_s=relative(b[0]),duration_s=(b[0]-a[0])*1e-9)
        for a,b in zip(rows,rows[1:]) if lo<=b[0] and a[0]<hi and b[0]-a[0] >= 300_000_000]
sstamp = next(x['stamp_ns'] for x in events if x.get('text','').startswith('Grasp motion settled'))
post = window(enc,START,sstamp)
j5=[r[1][4] for r in post]
dx=[b-a for a,b in zip(j5,j5[1:]) if b!=a]
first_stable=next(r for i,r in enumerate(post) if all(s[1][4]==post[-1][1][4] for s in post[i:]))
raw_keys=[r['raw_seq'] for r in rows]
quiet_cadence = [r for r in rows if 1.12 <= r['relative_to_action_result_s'] <= 2.54]
dx_raw = [b['J5_raw_word']-a['J5_raw_word'] for a,b in zip(quiet_cadence,quiet_cadence[1:])
          if b['J5_raw_word']!=a['J5_raw_word']]
dt_raw = [(b['raw_receive_ns']-a['raw_receive_ns'])*1e-6 for a,b in zip(quiet_cadence,quiet_cadence[1:])]
last_descent = window(sent, START-3*10**9, START+10**9)
near_writes = [dict(time_s=relative(r[0]),header_seq=r[2],J5_word=r[1][4],
                    J5_deg=(r[1][4]-2048)*TICK_DEG) for r in last_descent]
history_steady = next(r for i,r in enumerate(last_descent)
                      if all(s[1]==last_descent[-1][1] for s in last_descent[i:]))
last_before_result = next(r for r in reversed(last_descent) if r[0]<START)
summary=dict(run_id=RUN,bag_path=str(BAG),bag_sha256=hashlib.sha256(BAG.read_bytes()).hexdigest(),
    write_evidence=dict(terminal_six_position_words_first_seen_s=relative(history_steady[0]),
        last_before_action_result=dict(seq=last_before_result[2],time_s=relative(last_before_result[0]),
            J5_deg=(last_before_result[1][4]-2048)*TICK_DEG),
        last_writes=near_writes),
    after_short_bursts=dict(first_relative_s=quiet_cadence[0]['relative_to_action_result_s'],
        last_relative_s=quiet_cadence[-1]['relative_to_action_result_s'],n=len(quiet_cadence),
        raw_rx_interval_ms_range=[min(dt_raw),max(dt_raw)],
        J5_peak_to_peak_counts=max(r['J5_raw_word'] for r in quiet_cadence)-min(r['J5_raw_word'] for r in quiet_cadence),
        nonzero_direction_reversals=sum(a*b<0 for a,b in zip(dx_raw,dx_raw[1:]))),
    raw_command_functions=dict(types), post_result_to_station={
        'accepted_samples':len(rows),'all_six_words_matched':sum(r['matching_six_words'] for r in rows),
        'unique_raw_seq':len(set(raw_keys)),'unique_host_parse_stamps':len(set(r['raw_receive_ns'] for r in rows)),
        'unique_accepted_seq':len(set(r['accepted_seq'] for r in rows)),
        'raw_to_accepted_us_range':[min(r['raw_to_accepted_us'] for r in rows),max(r['raw_to_accepted_us'] for r in rows)],
        'raw_packet_seq_contiguous':all(b==a+1 for a,b in zip(raw_keys,raw_keys[1:]))},
    action_result_to_settle={'J5_min_max_words':[min(j5),max(j5)],'J5_pp_degrees':(max(j5)-min(j5))*TICK_DEG,
        'nonzero_direction_reversals':sum(a*b<0 for a,b in zip(dx,dx[1:])),
        'last_J5_change_then_flat_s':relative(first_stable[0]),'settle_confirmed_s':relative(sstamp),
        'transmitted_command_count':len(window(sent,START,sstamp)),
        'transmitted_six_position_word_vectors':sorted(set(r[1] for r in window(sent,START,sstamp))),
        'transmitted_velocity_field_lengths':sorted(set(r[3] for r in window(sent,START,sstamp))),
        'controller_desired_J5_distinct':len(set(r[1] for r in window(ctrl,START,sstamp)))},
    controller_goal_tolerances=goal_tolerances,
    all_published_controller_actual_velocity_vectors=[list(v) for v in sorted(all_velocity)],
    controller_state_around_result=near_controller,
    prior_ros_control_joint_commands=upstream,
    qualified_to_failure={'samples':len(window(enc,QUALIFIED,FAILED)),
        'J5_words':sorted(set(r[1][4] for r in window(enc,QUALIFIED,FAILED))),
        'J5_span_deg':(max(r[1][4] for r in window(enc,QUALIFIED,FAILED))-min(r[1][4] for r in window(enc,QUALIFIED,FAILED)))*TICK_DEG,
        'qualified_after_result_s':relative(QUALIFIED)},
    host_timestamp_gaps_ge_300ms_minus6_to_plus4={k:gaps(v,START-6*10**9,START+4*10**9)
        for k,v in [('raw',raw),('accepted',enc),('sdk_command',sent),('controller_state',ctrl)]},
    events=events, policy='offline bag only; host RX not a device acquisition stamp; full SDK write speed words unrecorded')
assert summary['bag_sha256']==next(f['sha256'] for f in json.loads((BAG.parent/'manifest.json').read_text())['files'] if f['path']==BAG.name)
(HERE/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
print(json.dumps({k:v for k,v in summary.items() if k!='events'},indent=2))
