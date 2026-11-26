"""Future single passive capture entry; NOT run in this offline preparation.

The pending budget and absent explicit authorization stop before any ROS import.
This subscribes to existing data only; never starts a camera/arm or configures it.
Producer owner/advanced/source-counter integration is still a separate gap.
"""
import argparse
import io
import json
import os
from pathlib import Path
import sys
import threading
import time


def confirmed_budget(path):
    value = json.loads(Path(path).read_text())
    if value.get('confirmation') != 'confirmed':
        raise ValueError('budget pending: 30+150 is a proposal, not a selected frame count')
    for key in ('warmup_pairs', 'analysis_pairs'):
        if type(value.get(key)) is not int or value[key] < 0:
            raise ValueError('explicit confirmed integer counts required')
    if not 1 <= value['warmup_pairs'] + value['analysis_pairs'] <= 2000:
        raise ValueError('confirmed input budget outside recorder bounds')
    return value


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan', type=Path, default=Path(__file__).with_name('capture_plan.json'))
    parser.add_argument('--print-plan', action='store_true')
    parser.add_argument('--allow-existing-ros-subscription', action='store_true')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--log-root', type=Path)
    parser.add_argument('--timeout-sec', type=float, default=60.)
    args = parser.parse_args(argv)
    if args.print_plan:
        print(args.plan.read_text())
        return 0
    try:
        budget = confirmed_budget(args.plan)
        if not args.allow_existing_ros_subscription:
            raise ValueError('future ROS subscription requires explicit authorization; offline task does not grant it')
        raise ValueError('real ROS entry disabled in isolated offline copy; no subscription or ticket authorization')
        if args.output is None or args.log_root is None or not 0 < args.timeout_sec <= 600:
            raise ValueError('new output path, mounted SanStand log-root and finite timeout required')
        mount = Path('/media/zhuyupei/SanStand')
        if not os.path.ismount(mount):
            raise ValueError('SanStand logs unavailable; no fallback')
        args.log_root.absolute().relative_to(mount)
        if not args.log_root.is_dir():
            raise ValueError('explicit log-root must already exist')
    except (OSError, ValueError, TypeError) as exc:
        print('NOT_STARTED: ' + str(exc), file=sys.stderr)
        return 78

    # Only the future authorized command reaches this block. It is not executed
    # by fixture tests, import checks, package verification or --print-plan.
    os.environ['ROS_LOG_DIR'] = str(args.log_root)
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import rospy
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    from recorder import RecordingSession
    from transport import ExactJoiner, RGBBudgetWindow
    from frozen_helpers import legacy, upstream
    rospy.init_node('isolated_rgbd_recorder_once', anonymous=True, disable_rosout=True)
    session = RecordingSession(args.output, 'live_observer', confirmed_budget=budget,
        expected_condition={'mode': budget.get('target_mode', 'unknown'),
                            'preset': budget.get('target_preset', 'high_accuracy')})
    # Existing configuration is recorded separately; it is never written.
    camera_configuration = rospy.get_param('/camera', {})
    total = budget['warmup_pairs'] + budget['analysis_pairs']
    window = RGBBudgetWindow(total)
    def context(envelope):
        envelope['source_input_index'] = window.indices[envelope['upstream_metadata']['source_stamp_ns']]
        envelope['configured_values'] = camera_configuration
        envelope['source_provenance'].update(
            note='passive messages; complete owner state/source counters not assumed',
            contextual_TF_feedback='not synthesized; owner/feedback integration remains an explicit readiness gap')
    joiner = ExactJoiner(session, on_envelope=context)
    gate = threading.RLock()
    subscribers = []
    def receive(message, name):
        with gate:
            if not session.accepting:
                return
            if (getattr(message, '_connection_header', None) or {}).get('callerid') != '/supervisor_camera':
                session.note_transport(name)
                session.transport_issue('publisher_owner_not_confirmed', stream=name)
                return
            try:
                source_stamp = (json.loads(message.data)['source_stamp_ns'] if name == 'metadata'
                                else message.header.stamp.to_nsec())
            except Exception as exc:
                session.note_transport(name)
                session.transport_issue('invalid_input_stamp_before_join', stream=name, detail=str(exc))
                return
            if name == 'rgb':
                if not window.receive_rgb(source_stamp):
                    session.note_transport(name)
                    session.event('outside_confirmed_input_interval', stream=name, source_stamp_ns=source_stamp)
                    return
                if window.duplicate_events:
                    session.transport_issue('duplicate_RGB_in_confirmed_input_interval', source_stamp_ns=source_stamp)
            elif window.received == total and source_stamp not in window.indices:
                session.note_transport(name)
                session.event('outside_confirmed_input_interval', stream=name, source_stamp_ns=source_stamp)
                return
            joiner.push(name, message)
    for name in upstream.PLANES:
        subscribers.append(rospy.Subscriber(upstream.BASE + name, Image, receive,
            callback_args=name, queue_size=32, buff_size=4*1024**2))
    subscribers.append(rospy.Subscriber(upstream.BASE + 'metadata', String, receive,
        callback_args='metadata', queue_size=32))
    for name, topic in [('rgb', camera_configuration.get('color_topic', '/supervisor/camera/color/image_raw')),
                        ('depth_processed', camera_configuration.get('depth_topic', '/supervisor/camera/depth/image_raw'))]:
        subscribers.append(rospy.Subscriber(topic, Image, receive, callback_args=name,
            queue_size=32, buff_size=4*1024**2))
    start = time.monotonic()
    try:
        while not rospy.is_shutdown() and time.monotonic()-start < args.timeout_sec:
            with gate:
                if window.finished(joiner.resolved_stamps):
                    break
            time.sleep(.01)
    finally:
        for subscriber in subscribers:
            subscriber.unregister()
        with gate:
            joiner.close(selected_stamps=window.indices)
            summary = session.close()  # Missing producer counters remain unknown.
    print(json.dumps(summary, ensure_ascii=False))
    return 0 if summary['observer_capture_complete'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
