import hashlib
import json
from pathlib import Path
import sys

import rosbag


stage = Path(__file__).resolve().parent
plan = json.loads((stage / 'plan.json').read_text())
work = Path(plan['worktree'])
output = Path(json.loads((stage / 'output.json').read_text())['output'])
sys.path.insert(0, str(work / 'tools'))
from experiment_storage import select

select('ssd', config_path=work / '.runtime/experiment_storage.json').validate(output)
record = Path((output / 'grasp_launcher.log').read_text().split('GRASP_RECORD_DIR=', 1)[1].splitlines()[0])
summary = json.loads((record / 'result_summary.json').read_text())
recorder = json.loads((record / 'recorder_outcome.json').read_text())
attempt = json.loads((record / 'current_pair_attempt.json').read_text())
assert summary['state'] == 'complete' and recorder['bag_closed'] and attempt.get('finished_ns')
selection = attempt.get('selection')
selection_stamp = int(selection['stamp_ns']) if selection else None
fields = ('state', 'request_id', 'participant', 'accepted', 'qualified', 'reason',
          'request_sha256', 'plan_id', 'lease_id', 'source_stamps_ns', 'stamp_ns', 'view_index')
events = {'motion': [], 'contact_handoff': [], 'observation_measurement': [], 'task': []}
invalidations = []
bag_path = record / 'keyframes.bag'
with rosbag.Bag(str(bag_path), 'r') as bag:
    topics = bag.get_type_and_topic_info().topics
    wanted = [topic for topic in topics if (
        ('follow_joint_trajectory' in topic and topic.endswith(('/goal', '/result')))
        or topic.startswith('/grasp_mode/contact_station_retirement_')
        or topic.startswith('/grasp_mode/observe_return_measurement_')
        or topic in ('/grasp/state', '/perception/unknown/detector_status'))]
    for topic, msg, stamp in bag.read_messages(topics=wanted):
        entry = dict(topic=topic, bag_stamp_ns=stamp.to_nsec())
        if selection_stamp is not None and entry['bag_stamp_ns'] < selection_stamp:
            continue
        if 'follow_joint_trajectory' in topic:
            if topic.endswith('/goal'):
                trajectory = msg.goal.trajectory
                entry.update(id=msg.goal_id.id, points=len(trajectory.points),
                    duration_sec=trajectory.points[-1].time_from_start.to_sec() if trajectory.points else None)
            else:
                entry.update(id=msg.status.goal_id.id, status=msg.status.status,
                    error_code=msg.result.error_code)
            events['motion'].append(entry)
        elif topic == '/grasp/state':
            entry.update(state=msg.state, active=msg.active, success=msg.success,
                         message=msg.message, state_stamp_ns=msg.header.stamp.to_nsec())
            events['task'].append(entry)
        else:
            data = json.loads(msg.data)
            if topic == '/perception/unknown/detector_status':
                if data.get('generation') != (selection or {}).get('generation'):
                    continue
                reason = (data.get('frame_timing') or {}).get('arrival_station_invalidated_reason')
                if reason:
                    invalidations.append(dict(entry, reason=reason, source_stamp_ns=data.get('source_stamp_ns')))
                continue
            event_group = 'contact_handoff' if '/contact_station_' in topic else 'observation_measurement'
            events[event_group].append(dict(entry, **{key: data[key] for key in fields if key in data}))

source_receipt = json.loads((output / 'SOURCE_LANDED.json').read_text())
load_receipt = json.loads((output / 'RELOAD_COMPLETED.json').read_text())
assert hashlib.sha256(Path(source_receipt['target']).read_bytes()).hexdigest() == load_receipt['validated_loaded_source_sha256']
report = dict(record=str(record), summary=summary, selection=selection, result=summary['result'],
              runner_returncode=attempt.get('runner_returncode'), launcher_error=attempt.get('launcher_error'),
              recorder_closed=recorder['bag_closed'], manual_return=attempt.get('manual_return'),
              manual_return_error=attempt.get('manual_return_error'), events=events,
              arrival_station_invalidations=invalidations, deployed_source=source_receipt,
              loaded_node=load_receipt['new'])
with (output / 'attempt_terminal.json').open('x') as stream:
    json.dump(report, stream, ensure_ascii=False, indent=2)
    stream.write('\n')
print(json.dumps(dict(record=str(record), result=report['result'],
    reason=summary['failure_reason'], runner_returncode=report['runner_returncode'],
    manual_return=(report['manual_return'] or {}).get('outcome'),
    manual_return_error=report['manual_return_error'], arrival_station_invalidations=invalidations,
    contact_handoff=events['contact_handoff'], motion=events['motion'], task=events['task'][-12:]),
    ensure_ascii=False))
