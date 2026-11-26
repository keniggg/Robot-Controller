"""Compare live held joint words and accepted feedback with a saved fault pose."""
import argparse
from collections import deque
import json
import math
from pathlib import Path
from threading import Lock
import time

import rospy
from alicia_flexible_grasp.robot.stationary_following import ARM_NAMES, accepted_stationary_window
from sensor_msgs.msg import JointState
from std_msgs.msg import Header, String

DRIVER = '/alicia_d_driver_node'
SAVED_RUNS = Path(__file__).with_name('timing') / 'timing_analysis.json'


def joint_words(message):
    by_name = dict(zip(message.name, message.position))
    return tuple(math.floor((by_name[name] + math.pi) * 4096 / (2 * math.pi) + .5)
                 for name in ARM_NAMES)


def run(seconds):
    saved = json.loads(SAVED_RUNS.read_text())
    goal = tuple(saved['runs'][-1]['identical_sdk_position_hold_windows'][-1]['sdk_position_words'])
    if rospy.get_param(DRIVER + '/joint_speed_deg_s') != 10.0:
        raise RuntimeError('device speed setting differs from the approved trial')
    rospy.init_node('observe_j5_fixed_hold', anonymous=True, disable_rosout=True)
    source = rospy.wait_for_message('/alicia_d/control_reference_epoch', Header, timeout=3)
    if source._connection_header['callerid'] != DRIVER:
        raise RuntimeError('unexpected epoch source')
    epoch = source.stamp.to_nsec()
    if rospy.get_param('/gui/joint_direct_mode') is not True:
        raise RuntimeError('passive diagnostic requires the existing manual mode')
    history = {'feedback': deque(maxlen=4096), 'hold': deque(maxlen=4096),
               'status': deque(maxlen=4096), 'epoch': deque(maxlen=4096)}
    lock = Lock()

    def receive(key, value):
        if value._connection_header.get('callerid') == DRIVER:
            with lock:
                history[key].append(value)

    subscriptions = [
        rospy.Subscriber(topic, kind, lambda m, k=key: receive(k, m), queue_size=40)
        for key, topic, kind in (
            ('feedback', '/alicia_d/accepted_joint_states', JointState),
            ('hold', '/alicia_d/sdk_command', JointState),
            ('status', '/alicia_d/actuation_status', String),
            ('epoch', '/alicia_d/control_reference_epoch', Header),
        )
    ]
    time.sleep(seconds)
    with lock:
        measured, holds, status, epochs = (tuple(history[k]) for k in ('feedback','hold','status','epoch'))
        now = rospy.Time.now().to_sec()
    report = dict(expected_words=goal, actual_latest_words=joint_words(holds[-1]) if holds else None,
                  samples=len(measured), hold_frames=len(holds), epoch_ns=epoch,
                  result='evidence_missing', motion_requested=False)
    if (not measured or not holds or not status or not epochs
            or any(e.stamp.to_nsec() != epoch for e in epochs)
            or not status[-1].data.startswith('CONFIRMED:')
            or rospy.get_param(DRIVER + '/joint_speed_deg_s') != 10.0):
        return report
    if report['actual_latest_words'] != goal:
        report['result'] = 'different_hold_pose'
        return report

    # Use only the last contiguous interval with the same full six-axis goal.
    first, last = holds[-1], holds[-1]
    for entry in reversed(holds[:-1]):
        if (entry.header.frame_id != 'sdk_transmitted' or joint_words(entry) != goal or
                not 0 < (first.header.stamp-entry.header.stamp).to_sec() <= .25):
            break
        first = entry
    if (last.header.frame_id != 'sdk_transmitted'
            or not 0 <= now - last.header.stamp.to_sec() <= .5):
        return report
    first_ns, last_ns = first.header.stamp.to_nsec(), last.header.stamp.to_nsec()
    same_goal = tuple(m for m in measured if first_ns <= m.header.stamp.to_nsec() <= last_ns)
    min_duration = float(rospy.get_param('/grasp/motion_settle_min_sec', .8))
    min_samples = int(rospy.get_param('/grasp/motion_settle_required_samples', 3))
    sample_period = float(rospy.get_param('/grasp/motion_settle_sample_sec', .05))
    epsilon = float(rospy.get_param('/grasp/motion_settle_position_epsilon_rad', .0025))
    report.update(same_goal_duration_sec=(last_ns-first_ns)/1e9, samples_same_goal=len(same_goal))
    try:
        report['stationary_window'] = accepted_stationary_window(
            same_goal, now_sec=now, epoch_ns=epoch, after_ns=first_ns,
            duration_sec=max(min_duration, sample_period*(min_samples-1)),
            position_epsilon_rad=epsilon, minimum_samples=min_samples)
    except ValueError as exc:
        report['observed_error'] = str(exc)
        report['result'] = 'no_qualifying_stationary_window'
    else:
        report['result'] = 'currently_stationary_at_original_hold'
        report['previous_transient_measured'] = False
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=3.0)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if not 1.5 <= args.seconds <= 120.:
        parser.error('use a finite observation window of 1.5 to 120 seconds')
    result = run(args.seconds)
    if args.output is not None:
        with args.output.open('x') as stream:
            json.dump(result, stream, indent=2)
            stream.write('\n')
    print(json.dumps(result), flush=True)
