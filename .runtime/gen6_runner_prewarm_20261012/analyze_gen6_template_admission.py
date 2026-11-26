"""Read sealed GEN6 topics to evaluate every original template pin condition."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path

import numpy as np
import rosbag
import rospy
from cv_bridge import CvBridge

from alicia_grasp_modes.unknown_pending_identity import initial_station_template, reference_binding


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    external = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller')
    session = external / 'ros_log/full_latest_frozen_no_skin_20261012T021050Z'
    record = external / 'grasp_records/20261012T101953.207970Z_4e3aa6eb22544ecc91e46d6de1d2cf0c'
    manifest = json.loads((record / 'manifest.json').read_text())
    assert manifest['state'] == 'complete' and manifest['recorder_closed'] is True
    authorization = json.loads((record / 'authorization.json').read_text())
    selected = authorization['selection']
    geometry_rows = [json.loads(line) for line in (session / 'gen6_watch/motion_boundary_6_1791800372743376796.jsonl').read_text().splitlines()]
    specific = [row for row in geometry_rows if row.get('kind') == 'geometry'
                and 'initial template receipt rejected' in row.get('reason', '')]
    assert len(specific) == 1
    failure = specific[0]
    now_ns = failure['source_ns']
    acquired_ns = 1791800395830269098
    latest_ns = 1791800396363036632
    objects, masks, statuses = {}, {}, {}
    received = {}
    bridge = CvBridge()
    topics = ['/perception/object', '/perception/object_mask', '/perception/unknown/detector_status']
    with rosbag.Bag(str(record / 'keyframes.bag')) as bag:
        for topic, message, recorded in bag.read_messages(topics=topics,
                start_time=rospy.Time.from_sec(selected['stamp_ns']/1e9),
                end_time=rospy.Time.from_sec((now_ns + 100_000_000)/1e9)):
            if topic.endswith('/detector_status'):
                status = json.loads(message.data)
                source = status.get('source_stamp_ns')
                statuses[source] = status
            else:
                source = message.header.stamp.to_nsec()
                (masks if topic.endswith('_mask') else objects)[source] = message
            received[(topic, source)] = recorded.to_nsec()
    acquired, status = statuses[acquired_ns], statuses[latest_ns]
    obj = objects[acquired_ns]
    pixels = bridge.imgmsg_to_cv2(masks[acquired_ns], desired_encoding='mono8')
    actual_mask = (bool(pixels.ndim == 2 and np.any(pixels)), masks[acquired_ns].header.frame_id,
                   hashlib.sha256(np.ascontiguousarray(pixels != 0, dtype=np.uint8).tobytes()).hexdigest(), pixels.shape)
    template = initial_station_template(status, selected)
    checks = dict(
        acquired_state_ready=acquired.get('state') == 'ready',
        acquired_detail_acquired=acquired.get('detail') == 'acquired',
        acquired_object_detected=bool(obj.detected),
        acquired_mask_nonempty=actual_mask[0],
        acquired_object_source_matches=obj.header.stamp.to_nsec() == acquired_ns,
        acquired_status_source_matches=acquired.get('source_stamp_ns') == acquired_ns,
        acquired_source_fresh_at_pin=acquired_ns <= now_ns < acquired_ns + 800_000_000,
        reference_binding_unchanged=reference_binding(acquired, selected) == reference_binding(status, selected),
        template_provenance_unchanged=initial_station_template(acquired, selected) == template,
        mask_frame_matches=actual_mask[1] == acquired['color_frame_id'],
        received_mask_sha_matches=actual_mask[2] == template['refined_mask_sha256'],
        received_mask_shape_matches=list(actual_mask[3]) == template['image_shape'],
    )
    assert [name for name, ok in checks.items() if not ok] == ['acquired_source_fresh_at_pin'], checks
    assert latest_ns <= now_ns < latest_ns + 800_000_000
    work = Path(__file__).resolve().parents[2]
    files = ['src/alicia_grasp_modes/src/alicia_grasp_modes/unknown_pending_identity.py',
             'src/alicia_grasp_modes/scripts/mode_aware_grasp_runner.py',
             '.runtime/run_reboot_realigned_grasp_20261010.py']
    result = dict(passed=True, classification='initial_acquired_template_expired_before_inference_start',
        record=str(record), manifest_sha256=hashlib.sha256((record/'manifest.json').read_bytes()).hexdigest(),
        selected=selected, earliest_irreversible_geometry=failure, acquired_source_ns=acquired_ns,
        current_tracked_source_ns=latest_ns, acquired_age_sec=(now_ns-acquired_ns)/1e9,
        current_tracked_age_sec=(now_ns-latest_ns)/1e9, original_maximum_sec=.8,
        original_template_pin_checks=checks,
        acquired_topic_recorded_ns={topic:received[(topic,acquired_ns)] for topic in topics},
        current_topic_recorded_ns={topic:received[(topic,latest_ns)] for topic in topics},
        acquired_mask_sha256=actual_mask[2], template_provenance=template,
        observer_geometry_reason_counts=dict(Counter(row.get('reason') for row in geometry_rows if row.get('kind')=='geometry')),
        mechanism='local selection retirement converts each later true ObjectPose copy to false; producer remains tracked',
        source_sha256={name:hashlib.sha256((work/name).read_bytes()).hexdigest() for name in files},
        fixed_code_deployed=False, guard_relaxed=False, motion_commands_sent=False, temperature_queried=False)
    args.output.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(dict(passed=True,output=str(args.output),checks=checks,
                         acquired_age_sec=result['acquired_age_sec'],current_tracked_age_sec=result['current_tracked_age_sec']),ensure_ascii=False))


if __name__ == '__main__':
    main()
