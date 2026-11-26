"""Original FK proposal search, with a measured then replayed clock transcript.

The first run uses the actual monotonic clock and the original bounded solver.
Subsequent runs replay THAT offline run's clock calls, not historical runtime
timing. Neither mode reconstructs MoveIt's missing planning scene or grants
execution. Original ROS stamps are input evidence and are never rebased.
"""
import argparse
import copy
import json
import math
import os
from pathlib import Path
import sys
import time

from .catalog import load_catalog, verify_record
from .evidence import checked_path, digest, plain, read_json, reference, write_new


class ClockTranscript:
    def __init__(self, recorded=None):
        self.recorded = recorded
        self.rows = []
        self.index = 0

    def __call__(self):
        frame = sys._getframe(1)
        caller = dict(path=str(Path(frame.f_code.co_filename).resolve()),
                      function=frame.f_code.co_name, line=frame.f_lineno)
        if self.recorded is None:
            value = time.monotonic()
            self.rows.append(dict(caller=caller, monotonic_sec=value))
        else:
            if self.index >= len(self.recorded):
                raise RuntimeError('clock transcript exhausted; no invented elapsed time')
            row = self.recorded[self.index]
            if row['caller'] != caller:
                raise RuntimeError('clock call site differs from measured run')
            value = row['monotonic_sec']
        if type(value) not in (float, int) or not math.isfinite(value):
            raise RuntimeError('nonfinite clock transcript')
        self.index += 1
        return value

    def finish(self):
        if self.recorded is not None and self.index != len(self.recorded):
            raise RuntimeError('unconsumed clock calls; search diverged')


def load_inputs(case, path):
    import numpy as np
    from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry
    from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk
    from alicia_grasp_modes.silhouette_observation_view_source import array_fingerprint

    verify_record(case)
    meta_ref = reference(path)
    meta = read_json(meta_ref)
    audit_ref = dict(path=meta['source_audit_path'], sha256=meta['source_audit_sha256'])
    if audit_ref not in [{k:r[k] for k in ('path','sha256')} for r in case['current_audit_refs']]:
        raise ValueError('source audit is not a current-attempt audit in the case inventory')
    audit = read_json(audit_ref)
    failure = audit.get('observation_failure_diagnostics')
    original_source = (failure['source']['captured_audit'] if failure
                       else audit['selected']['observation_source_audit'])
    original_search = (failure['joint_space_fk_search']['audit'] if failure
                       else audit['selected']['observation_view']['proposal_search'])
    if meta['source_audit'] != original_source or meta['original_search_audit'] != original_search:
        raise ValueError('recovered evidence differs from the original producer audit')
    if (meta['configuration_path'] != case['params_ref']['path']
            or meta['configuration_sha256'] != case['params_ref']['sha256']
            or meta['bag_path'] != case['bag_ref']['path']
            or meta['sealed_bag_sha256'] != case['bag_ref']['sha256']
            or meta['manifest_sha256'] != case['manifest_ref']['sha256']
            or meta['exact_stamp_ns'] != audit['snapshot_stamp_ns']
            or meta['source']['binding']['snapshot_stamp_ns'] != audit['snapshot_stamp_ns']):
        raise ValueError('historical source/configuration/record binding differs')
    checked_path(case['params_ref'])
    arrays_ref = dict(path=str(path.with_name('source.npz')), sha256=meta['source_npz_sha256'])
    with np.load(checked_path(arrays_ref), allow_pickle=False) as archive:
        arrays = {key: archive[key].copy() for key in archive.files}
    checks = {}
    for key, field in (
            ('raw_depth','raw_depth_sha256'), ('raw_mask','raw_mask_sha256'),
            ('points_base','support_points_sha256'), ('corners_base','conservative_target_corners_sha256'),
            ('tool_from_camera','tool_camera_sha256'), ('base_from_optical','base_optical_sha256'),
            ('base_from_tool','frozen_tool_reference_sha256')):
        actual = array_fingerprint(arrays[key])
        checks[field] = dict(actual=actual, expected=original_source[field],
                             exact=actual == original_source[field])
    arrival = meta['arrival_audit']
    if arrival != original_source['arrival_projection']:
        raise ValueError('arrival evidence differs')
    for key, field in (('prism_base','prism_sha256'),('rgb_valid','rgb_valid_sha256'),
                       ('invalid_integral','invalid_integral_sha256')):
        actual = array_fingerprint(arrays[key])
        checks[field] = dict(actual=actual, expected=arrival[field], exact=actual == arrival[field])
    if not all(c['exact'] for c in checks.values()):
        raise ValueError('frozen input arrays do not match original fingerprints')
    model_ref = dict(path=meta['model_path'], sha256=meta['model_sha256'])
    model = checked_path(model_ref)
    if model_ref['sha256'] != original_search['model_sha256']:
        raise ValueError('FK model differs from original search')
    fk = SerialUrdfFk(model.read_text(), ['Joint%d' % n for n in range(1,7)])
    source = copy.deepcopy(meta['source'])
    source.update({key: arrays[key] for key in
                   ('points_base','corners_base','center_base','tool_from_camera','base_from_tool')})
    source['arrival_projection'] = dict(audit=arrival, **{key:arrays[key] for key in
                                        ('prism_base','rgb_valid','invalid_integral')})
    gripper = dict(meta['gripper'])
    for key in ('finger_size_xyz_m','palm_size_xyz_m'):
        gripper[key] = np.asarray(gripper[key])
    arguments = dict(source=source, current_joint_positions=meta['current_joint_positions'],
        fk=fk, gripper=GripperGeometry(**gripper), opening_width_m=meta['opening_width_m'],
        gaps=meta['gaps'], depth_uncertainty_m=meta['depth_uncertainty_m'],
        side_depth_uncertainty_m=meta['side_depth_uncertainty_m'],
        joint_error_bounds_rad=meta['joint_error_bounds_rad'],
        endpoint_error_bounds_rad=meta['endpoint_error_bounds_rad'],
        predicted_gain_target_m=meta['predicted_gain_target_m'],
        max_directions=original_search['max_qualified_directions'],
        max_iterations=original_search['max_iterations'], max_seconds=original_search['max_seconds'],
        max_search_directions=original_search['max_search_directions'],
        proposal_image_reserve_px=original_search['proposal_image_reserve_px'])
    binding = dict(case_id=case['id'], record_id=case['record_id'], metadata=meta_ref,
        arrays=arrays_ref, original_audit=audit_ref, original_model=model_ref,
        configuration=case['params_ref'], source_stamp_ns=meta['exact_stamp_ns'],
        original_bag=case['bag_ref'], bag_rehashed_this_run=False,
        array_checks=checks, source_binding=meta['source']['binding'],
        inputs_sha256=digest({k:v for k,v in arguments.items() if k not in ('fk','gripper')}),
        gripper=meta['gripper'], model_sha256=meta['model_sha256'])
    return arguments, binding, original_search


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--catalog', type=Path, required=True)
    parser.add_argument('--case', required=True)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--replay-clock', type=Path)
    args = parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('kernel-isolated entry required')
    from alicia_grasp_modes import reachable_observation_views as production
    case = next(c for c in load_catalog(args.catalog)['cases'] if c['id'] == args.case)
    arguments, binding, historical = load_inputs(case, args.source.resolve(strict=True))
    sources = reference(os.environ['INTEGRATED_SOURCE_MANIFEST'])
    expected = None
    if args.replay_clock:
        expected = read_json(reference(args.replay_clock))
        if (expected['kind'] != 'measured_offline_fk_clock_transcript'
                or expected['input_binding'] != binding or expected['source_manifest'] != sources):
            raise ValueError('clock recording belongs to different inputs or sources')
        values = expected['calls']
        if not values or any(a['monotonic_sec'] > b['monotonic_sec'] for a,b in zip(values,values[1:])):
            raise ValueError('monotonic transcript invalid')
    clock = ClockTranscript(None if expected is None else expected['calls'])
    wall0, cpu0 = time.monotonic(), time.process_time()
    candidates, report = production.generate_reachable_observation_views(**arguments, clock=clock)
    resources = dict(wall_sec=time.monotonic()-wall0, cpu_sec=time.process_time()-cpu0,
                     cpu_affinity=sorted(os.sched_getaffinity(0)), math_threads=1)
    clock.finish()
    semantic = plain(dict(candidates=candidates, report=report))
    semantic_sha = digest(semantic)
    output = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    if expected is None:
        transcript = dict(schema=1, kind='measured_offline_fk_clock_transcript',
            historical_clock=False, timestamps_are_current_process_monotonic=True,
            input_binding=binding, source_manifest=sources, calls=clock.rows,
            semantic_sha256=semantic_sha, resources=resources)
        clock_ref = write_new(output/'clock_transcript.json', transcript)
    else:
        clock_ref = reference(args.replay_clock)
    passed = (report['status'] != 'invalid_input' and
              (expected is None or expected['semantic_sha256'] == semantic_sha))
    result = dict(schema=1, kind='production_fk_observation_proposal_replay', passed=passed,
        mode='actual_monotonic_budget' if expected is None else 'recorded_offline_clock',
        input_binding=binding, source_manifest=sources, clock=clock_ref,
        clock_call_count=clock.index, semantic_sha256=semantic_sha, output=semantic,
        resources=resources, production_search_function=reference(Path(production.__file__)),
        historical_search_summary={k:historical.get(k) for k in
            ('status','max_seconds','candidate_count','elapsed_sec','attempted_direction_count')},
        original_ros_stamps_preserved=True, historical_monotonic_trace_available=False,
        real_budget_measured_this_run=expected is None,
        original_safety_checks_modified=False, moveit_planning_executed=False,
        complete_observation_decision=False, task_state_machine_executed=False,
        physical_simulation=False, execution_authority=False, end_to_end_grasp_success=False)
    write_new(output/'observation_result.json', result)
    print(json.dumps(dict(passed=passed, mode=result['mode'], semantic_sha256=semantic_sha,
        status=report['status'], candidate_count=len(candidates), clock_calls=clock.index,
        reported_elapsed_sec=report['elapsed_sec'], resources=resources), ensure_ascii=False))
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
