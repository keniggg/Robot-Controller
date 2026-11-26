"""Use only the recorded bag to compare commands and encoder feedback."""
import json
import math
from pathlib import Path
import sys

import numpy as np
import rosbag

names = tuple(f'Joint{i}' for i in range(1, 7))
encoder = '/alicia_d/accepted_joint_states'
sdk = '/alicia_d/sdk_command'
jtc = '/alicia_controller/state'
goal = '/alicia_controller/follow_joint_trajectory/goal'
result = '/alicia_controller/follow_joint_trajectory/result'
gui = '/gui/joint_direct_mode'
grasp = '/grasp/state'
origin = 1795504158401914834


def summarize(rows, start, end):
    stamps = [stamp for stamp, _ in rows if start <= stamp < end]
    data = np.array([value for stamp, value in rows if start <= stamp < end])
    if not len(stamps):
        return {'samples': 0}
    changes = np.diff(data, axis=0)
    reversals = []
    for axis in changes.T:
        direction = np.sign(axis[np.abs(axis) > 1e-6])
        reversals.append(int(np.count_nonzero(direction[1:] * direction[:-1] < 0)))
    return {'samples': len(stamps), 'first_ns': stamps[0], 'last_ns': stamps[-1],
            'max_sample_gap_sec': max((b-a for a, b in zip(stamps, stamps[1:])), default=0) * 1e-9,
            'peak_to_peak_deg': np.rad2deg(np.ptp(data,axis=0)).tolist(),
            'change_deg': np.rad2deg(data[-1] - data[0]).tolist(),
            'reversals': reversals, 'distinct_vectors': len(np.unique(np.round(data, 8), axis=0))}


def reorder(message_names, values):
    return tuple(values[message_names.index(name)] for name in names)


with rosbag.Bag(sys.argv[1]) as bag:
    series = {encoder: [], sdk: [], jtc+':desired': [], jtc+':actual': []}
    actions, stages, modes = [], [], []
    topics = [encoder, sdk, jtc, goal, result, gui, grasp]
    for topic, message, receive in bag.read_messages(topics=topics):
        if topic in (encoder, sdk) and all(name in message.name for name in names):
            series[topic].append((message.header.stamp.to_nsec(), reorder(message.name, message.position)))
        if topic == jtc:
            ts = message.header.stamp.to_nsec()
            for field in ('actual', 'desired'):
                series[topic+':'+field].append((ts, reorder(message.joint_names, getattr(message, field).positions)))
        if topic == goal:
            actions.append(dict(kind='goal', stamp_ns=message.header.stamp.to_nsec(),
                receive_ns=receive.to_nsec(), id=message.goal_id.id,
                final_q_rad=reorder(message.goal.trajectory.joint_names,message.goal.trajectory.points[-1].positions),
                duration_sec=message.goal.trajectory.points[-1].time_from_start.to_sec()))
        if topic == result:
            actions.append(dict(kind='result', stamp_ns=message.header.stamp.to_nsec(),
                receive_ns=receive.to_nsec(), id=message.status.goal_id.id,
                state=message.status.status,error_code=message.result.error_code))
        if topic == gui:
            modes.append(dict(receive_ns=receive.to_nsec(),manual=bool(message.data)))
        if topic == grasp:
            stages.append(dict(stamp_ns=message.header.stamp.to_nsec(),receive_ns=receive.to_nsec(),
                state=message.state,active=message.active,text=message.message))

completion = next(row['stamp_ns'] for row in actions if row['kind']=='result')
settle = next(row['stamp_ns'] for row in stages if 'correcting observation endpoint' in row['text'])
station = next(row['stamp_ns'] for row in stages if 'qualified observation station' in row['text'])
released = next(row['stamp_ns'] for row in stages if not row['active'] and row['state']=='FAILED')
recorded_end = max(stamp for rows in series.values() for stamp, _ in rows)+1
windows = [('penultimate_5s_of_action',completion-10_000_000_000,completion-5_000_000_000),
           ('last_5s_of_action',completion-5_000_000_000,completion),
           ('action_result_to_stationary_confirmation',completion,settle),
           ('stationary_confirmation_to_qualified_station',settle,station),
           ('qualified_station_to_failure_release',station,released),
           ('failure_release_to_end_of_bag',released,recorded_end)]
data = {'joint_names':names,'action_events':actions,'manual_topic_events':modes,'task_stages':stages,
        'time_windows': {name: {'start_ns':a, 'end_ns':b,
            'signals': {topic:summarize(rows,a,b) for topic,rows in series.items()}}
            for name,a,b in windows}}
with Path(sys.argv[2]).open('x') as out:
    json.dump(data,out,indent=2,ensure_ascii=False)
for name, window in data['time_windows'].items():
    print(name, (window['end_ns']-window['start_ns'])*1e-9)
    for topic,v in window['signals'].items():
        print(topic, v['samples'], np.round(v.get('peak_to_peak_deg',[]),3),
              v.get('reversals'),v.get('max_sample_gap_sec'))
print('modes', modes)
