"""One same-frame raw/fault-depth contrast with captured SDK/FK transform.

Host main owns only run_isolated. The diagnostic wrapper is recorded verbatim
in command.json; original algorithms remain bound to the R1170 manifest.
No physics, ROS node, prediction, truth geometry, or task authority is used.
"""
import argparse
import copy
import hashlib
import json
import os
from pathlib import Path
import sys

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/'
         'simulation_supplement_completion_20261109T041430Z')
HELPER = W/'.runtime/simulation_resume_r1017/paired_depth_r1180b.py'
P = C/'link_r1175/experiments/gpu_render_task_r1177/physics'
MANIFEST = C/'source_manifest_r1170.json'
MANIFEST_SHA = 'dc3acd07b6893b0ed135744b6274247e4c45a1c11ba84a34abc866cfb6bf98f6'
REASON = 'rgb_instance_not_supported_by_current_target_depth'


def require(ok, why):
    if not ok:
        raise ValueError(why)


def worker(output, helper_sha):
    require(os.environ.get('INTEGRATED_SANDBOX') == '1' and
            os.readlink('/proc/self/ns/net') != os.environ.get('INTEGRATED_HOST_NET_NS'),
            'network-denied kernel isolation required')
    from simulation_validation.evidence import reference, checked_path, write_new, plain, canonical
    from simulation_validation.segmentation_capture import load_record
    from simulation_validation.unknown_packet import load_packet
    import numpy as np
    import cv2
    from alicia_grasp_modes import rgb_instance as rgb_module
    from alicia_grasp_modes import observation_appearance as appearance_module
    from alicia_grasp_modes.observation_arrival_confirmation import ObservationArrivalConfirmation
    from alicia_grasp_modes.tabletop import segment_with_support_fallback, _matching_candidates

    require(reference(HELPER)['sha256'] == helper_sha, 'prepared helper bytes changed')
    require(reference(MANIFEST)['sha256'] == MANIFEST_SHA, 'R1170 manifest changed')
    cv2.setNumThreads(1)
    config_path = P/'production_graph/perception_process/configuration.json'
    settings = json.loads(config_path.read_bytes())
    criteria = json.loads((P/'configuration_criteria.json').read_bytes())
    require(criteria['frozen_source_manifest'] == reference(MANIFEST), 'task source binding differs')
    capture_path = P/'production_graph/perception_process/segmentation_failure/capture.json'
    capture = json.loads(capture_path.read_bytes())
    require(capture['original_function'].endswith('.segment_with_support_fallback') and
            capture['world_truth_used'] is False and capture['original_gates_changed'] is False,
            'not an original sensor-only segmentation capture')
    record = capture['records'][-1]
    args, kwargs = load_record(record)
    require(len(args) == 4 and set(kwargs) == {
        'anchor', 'last', 'reference_plane_base', 'prefer_current_support'} and
        kwargs['prefer_current_support'] is True, 'unexpected captured arrival arguments')
    captured_depth, intrinsics, transform, config = args
    # Use the latest actually rejected arrival frame, not a frame selected by
    # its replay result. Source-call time is later than image exposure time.
    messages_path = P/'production_graph/messages.jsonl'
    rejected = []
    for line_number, line in enumerate(messages_path.read_text().splitlines(), 1):
        row = json.loads(line)
        if row.get('topic') != '/perception/unknown/detector_status':
            continue
        status = json.loads(row['data'])
        if status.get('observation_measurement', {}).get('reason') == REASON:
            rejected.append((line_number, row, status))
    require(len(rejected) == 34, 'expected 34 recorded arrival depth rejections')
    line_number, message, status = rejected[-1]
    stamp = status['color_stamp_ns']
    request = status['observation_measurement']['request']
    require(status['exact_rgbd'] is True and status['depth_stamp_ns'] == stamp and
            request['arrival_stamp_ns'] <= stamp <= request['capture_deadline_ns'] and
            stamp <= record['timing']['source_clock_ns'] <= request['capture_deadline_ns'],
            'captured final call is not within the real arrival window')
    matches = []
    for path in sorted((P/'public_sensor_stream').glob('frame_*/sensor.json')):
        if json.loads(path.read_bytes())['stamp_ns'] == stamp:
            matches.append(path.parent)
    require(len(matches) == 1, 'source stamp must bind one recorded public frame')
    public_dir = matches[0]
    derived_dir = P/'derived_sensor_stream'/public_dir.name
    public_meta, public = load_packet(public_dir)
    derived_meta, derived = load_packet(derived_dir)
    require({k:v for k,v in public_meta.items() if k != 'arrays_sha256'} ==
            {k:v for k,v in derived_meta.items() if k != 'arrays_sha256'}, 'paired metadata differs')
    require(all(np.array_equal(public[k], derived[k]) for k in public if k != 'depth_raw'),
            'paired inputs differ beyond depth')
    camera = public_meta['camera']
    require(list(intrinsics) == [camera[k] for k in ('fx','fy','cx','cy')],
            'captured image intrinsics differ')
    # This task feeds original TF from accepted quantized SDK joints. The
    # sensor packet separately records the physical rendering camera pose.
    # Prove the captured algorithm T against its real accepted-FK brackets;
    # neither branch replaces it with physical rendering truth.
    tf_root = P/'production_graph/observed_robot_tf'
    tf_contract_path = tf_root/'contract.json'
    tf_trace_path = tf_root/'accepted_tf.jsonl'
    tf_contract = json.loads(tf_contract_path.read_bytes())
    require(criteria['feedback_model'] == 'sdk_encoder' and
            tf_contract['ground_truth_transform_input'] is False and
            tf_contract['source_timestamps_preserved'] is True and
            tf_contract['position_source'] == 'accepted measured positions after original SDK quantization',
            'recorded SDK/FK transform provenance is required')
    tf_rows = [json.loads(line) for line in tf_trace_path.read_text().splitlines()]
    before = max((r for r in tf_rows if r['source_stamp_ns'] <= stamp),
                 key=lambda r:r['source_stamp_ns'])
    after = min((r for r in tf_rows if r['source_stamp_ns'] >= stamp),
                key=lambda r:r['source_stamp_ns'])
    require(before['ground_truth_used'] is False and after['ground_truth_used'] is False and
            before['positions'] == after['positions'] and before['transform'] == after['transform'],
            'this diagnostic requires the recorded stationary FK bracket')
    initial_dir = P/'public_sensor_stream/frame_000000'
    initial_meta, initial_packet = load_packet(initial_dir)
    require(initial_meta['run_id'] == public_meta['run_id'], 'fixed mount belongs to another run')
    measured_transform_residual = float(np.max(np.abs(
        np.asarray(before['transform']) @ initial_packet['T_tool_camera_link'] - transform)))
    require(measured_transform_residual <= 1e-12,
            'captured original T is not the recorded accepted-FK plus fixed mount')
    packet_transform = public['T_base_camera_link']
    transform_residual = float(np.max(np.abs(transform-packet_transform)))
    translation_difference = transform[:3,3]-packet_transform[:3,3]
    rotation_difference_rad = float(np.arccos(np.clip(
        (np.trace(transform[:3,:3].T @ packet_transform[:3,:3])-1.)/2., -1., 1.)))
    transform_provenance = dict(
        algorithm_input='exact captured original SDK/FK image-time transform',
        render_pose_used_as_algorithm_input=False,
        accepted_fk_brackets=[before, after],
        captured_vs_recorded_stationary_fk_mount_max_abs=measured_transform_residual,
        captured_minus_render_translation_m=translation_difference.tolist(),
        translation_difference_norm_m=float(np.linalg.norm(translation_difference)),
        rotation_difference_rad=rotation_difference_rad,
        render_pose_difference_is_roundoff_only=False,
        source_contract=reference(tf_contract_path), source_trace=reference(tf_trace_path),
        source_implementations=[reference(W/name) for name in (
            'simulation_validation/observed_robot_tf.py',
            'simulation_validation/production_sensor_graph.py',
            'simulation_validation/live_telemetry.py')])
    depths = {name: packet['depth_raw'].astype(np.float32)*camera['depth_scale']
              for name, packet in [('original', public), ('disturbed', derived)]}
    require(np.array_equal(captured_depth, depths['disturbed']),
            'final source call depth is not this recorded disturbed frame')
    require(np.array_equal(kwargs['anchor'].position_base, status['anchor_position_base']) and
            np.array_equal(kwargs['reference_plane_base'], status['reference_support_plane_base']) and
            np.array_equal(kwargs['anchor'].support_footprint_base,
                           status['reference_support_footprint_base']), 'recorded target state differs')
    minimum_quality = float(settings['parameters_tree'].get('unknown_perception', {}).get(
        'minimum_geometry_quality', 0.5))
    original_state = canonical(record['structure'])
    array_digest = reference(checked_path(record['arrays']))

    class AppearanceBoundary(BaseException):
        pass

    # Observe original locals, without replacing any computation or decision.
    # The explicit stop occurs at the first appearance function entry, before
    # absent historical appearance inputs can be consumed or approved.
    def replay(depth):
        state = copy.deepcopy(kwargs)
        cfg = copy.deepcopy(config)
        probe = ObservationArrivalConfirmation(cfg, state['anchor'], state['last'],
            state['reference_plane_base'], None, None, minimum_quality)
        attempts, refinements = [], []
        def trace(frame, event, value):
            if event == 'call' and frame.f_code is appearance_module.match_observation_appearance.__code__:
                raise AppearanceBoundary()
            if (frame.f_code.co_filename == rgb_module.__file__ and
                    frame.f_code.co_name == 'attempt' and event in ('return', 'exception')):
                local = frame.f_locals
                row = {key: plain(local[key]) for key in (
                    'support_expansion','support_count','trusted_retained','retained','expansion',
                    'ax0','ay0','ax1','ay1','support_audit') if key in local}
                if 'chosen' in local:
                    row['rgb_instance_pixels'] = int(np.count_nonzero(local['chosen']))
                if event == 'exception':
                    row.update(event=event, exception_type=value[0].__name__, reason=str(value[1]))
                else:
                    row.update(event=event, returned=value is not None)
                if row not in attempts:
                    attempts.append(row)
            if (frame.f_code is rgb_module._refine_candidate_measured.__code__ and
                    event == 'return' and value is not None):
                refinements.append(plain(value.metrics))
            return trace
        result = dict(depth_valid_pixels=int(np.count_nonzero(depth)), attempts=attempts,
                      completed_refinements=refinements, appearance_evaluated=False,
                      arrival_qualified=False, motion_authorized=False)
        try:
            segmented = segment_with_support_fallback(depth, intrinsics, transform, cfg, **state)
            result.update(segmentation_metrics=plain(segmented.metrics),
                candidate_count=len(segmented.candidates),
                original_metric_match_count=len(_matching_candidates(segmented.candidates,
                    state['anchor'], state['last'], cfg)))
            require(sys.gettrace() is None, 'unexpected pre-existing Python tracer')
            sys.settrace(trace)
            probe.observe(segmented, public['color_bgr'], depth, intrinsics, transform, stamp)
            raise RuntimeError('diagnostic unexpectedly crossed the appearance boundary')
        except AppearanceBoundary:
            result.update(outcome='stopped_before_original_appearance',
                          reason=None, depth_stage_reached_appearance=True)
        except ValueError as error:
            result.update(outcome='original_gate_rejected', reason=str(error),
                          depth_stage_reached_appearance=False)
        finally:
            sys.settrace(None)
        return result

    # Disturbed first: observed-reason reproduction is a prerequisite for a
    # causal interpretation of the paired original-depth result.
    disturbed = replay(depths['disturbed'])
    original = replay(depths['original'])
    reproduced = disturbed['reason'] == REASON
    depth_causal = reproduced and original['depth_stage_reached_appearance']
    require(canonical(record['structure']) == original_state and
            reference(checked_path(record['arrays'])) == array_digest, 'recorded state changed')
    refs = [config_path, capture_path, messages_path, P/'configuration_criteria.json',
            tf_contract_path, tf_trace_path, initial_dir/'sensor.json', initial_dir/'sensor.npz',
            public_dir/'sensor.json', public_dir/'sensor.npz',
            derived_dir/'sensor.json', derived_dir/'sensor.npz']
    report = dict(schema=1, kind='same_frame_original_target_depth_stage_contrast',
        scope='single recorded arrival frame; no appearance, three-frame confirmation or physical task acceptance',
        helper=reference(HELPER), source_manifest=reference(MANIFEST), input_refs=[reference(p) for p in refs],
        captured_arrays=record['arrays'], captured_call=record['timing']['call'],
        captured_call_source_clock_ns=record['timing']['source_clock_ns'],
        detector_message_line=line_number, frame_name=public_dir.name, source_stamp_ns=stamp,
        calibration_transform_max_abs_residual=transform_residual,
        transform_provenance=transform_provenance,
        prior_failed_diagnostic=reference(C/'paired_depth_r1180/isolation_result.json'),
        replay_transform='exact captured original segmentation transform, shared by both arms',
        source_time_sec=public_meta['simulation_time_sec'], recorded_arrival_request=request,
        changed_depth_pixels=int(np.count_nonzero(public['depth_raw'] != derived['depth_raw'])),
        changed_nonzero_depth_values=int(np.count_nonzero((derived['depth_raw'] != 0) &
                                      (public['depth_raw'] != derived['depth_raw']))),
        disturbed=disturbed, original=original, disturbed_reason_reproduced=reproduced,
        evidence_supports_depth_fault_cause_at_this_pose=depth_causal,
        interpretation=('removing the recorded depth fault cleared this original depth stage at the same pose'
            if depth_causal else 'paired outcome does not isolate depth fault as sufficient cause; inspect original gates'),
        complete_arrival_qualification=False, physical_steps=0, world_truth_used=False,
        production_modified=False, source_timestamps_rewritten=False,
        appearance_stop_is_diagnostic_only=True, target_state_origin='captured original algorithm arguments',
        limitation='no conclusion about another pose, restored later frames, task success or real-time acceptance')
    write_new(Path(output)/'results.json', report)
    require(reproduced, 'disturbed original rejection was not reproduced; contrast is inconclusive')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=C/'paired_depth_r1180b')
    args = parser.parse_args()
    sys.path.insert(0, str(W))
    from simulation_validation.isolation import run_isolated
    source = HELPER.read_text()
    sha = hashlib.sha256(HELPER.read_bytes()).hexdigest()
    require(hashlib.sha256(MANIFEST.read_bytes()).hexdigest() == MANIFEST_SHA, 'R1170 manifest changed')
    # The wrapper is new diagnostic code, so its exact bytes live in the
    # bounded command instead of being misrepresented as an R1170 import.
    body = source.split('\nif __name__ ==')[0]
    body += '\nworker(%r, %r)\n' % (str(args.output), sha)
    result = run_isolated(args.output, MANIFEST, ['-c', body],
                          cpus=[4,5], timeout_sec=180, backend='ssd')
    print(json.dumps(result, ensure_ascii=False))
    require(result['passed'] is True, 'paired replay isolation or reproduction failed')


if __name__ == '__main__':
    main()
