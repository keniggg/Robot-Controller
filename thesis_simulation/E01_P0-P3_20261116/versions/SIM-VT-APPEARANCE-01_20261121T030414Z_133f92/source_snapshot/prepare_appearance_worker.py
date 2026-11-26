"""Produce the small APPEARANCE-01 worker overlay from byte-pinned PILOT-02 sources."""
import argparse
import difflib
import hashlib
from pathlib import Path

WORKER_SHA = 'ac02ff92e746e0c0148649c10d3ee2c5c789b84c38ab9b59f275dc3a664ef5f7'
BOOT_SHA = 'c8b7e62a7df6476195c6e96888afdb4b9e0e4ded25fe8341a1cb3d23c6f0f46d'
PROTOCOL = 'APPEARANCE_01_SAME_PROCESS'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def checked(path, expected):
    if digest(path) != expected:
        raise ValueError(f'Unexpected archived source identity: {path}')
    return path.read_text(encoding='utf-8')


def once(source, old, new):
    if source.count(old) != 1:
        raise ValueError(f'Overlay anchor is ambiguous or absent: {old[:90]}')
    return source.replace(old, new, 1)


def record(out, changes):
    patch = []
    for name, old, new in changes:
        compile(new, name, 'exec')
        (out / name).write_text(new, encoding='utf-8')
        patch.extend(difflib.unified_diff(old.splitlines(keepends=True), new.splitlines(keepends=True),
                                        f'PILOT-02/{name}', f'APPEARANCE-01/{name}'))
    (out/'appearance_worker.patch').write_text(''.join(patch), encoding='utf-8')


def stage(parent, out):
    worker_name = 'research_observation_pilot.py'
    boot_name = 'bootstrap_observation_pilot.py'
    before = checked(parent/'source/worktree/simulation_validation'/worker_name, WORKER_SHA)
    boot_before = checked(parent/'source'/boot_name, BOOT_SHA)
    boot = once(boot_before, "'OBS_PILOT_02_SAME_PROCESS'", repr(PROTOCOL))
    worker = once(before, "p['protocol']=='OBS_PILOT_02_SAME_PROCESS'", f"p['protocol']=='{PROTOCOL}'")
    worker = once(worker, "PREFLIGHT_STATUSES =", """NATIVE_ADMISSION_SHA = 'dec302dd5d780239ab9057d6c965253cc42e0f3db2b0327da66d0b30a43deed2'
APPEARANCE_REFERENCE = [0, 0, 0, 1]
PREFLIGHT_STATUSES =""")
    worker = once(worker, 'def run(argv, *, step_engine, write_reference, check_stop_deadline):', '''def validate_appearance(row, config_sha, model_sha, renderer_sha, condition_id):
    actual = row['appearance']
    need(actual['config_sha256'] == config_sha and actual['condition_id'] == condition_id and
         actual['physical_model_sha256'] == actual['visual_model_source_sha256'] == model_sha and
         actual['renderer_sha256'] == renderer_sha and actual['scene_worktop_rgba'] == APPEARANCE_REFERENCE,
         'APPEARANCE_FRAME_NOT_BOUND_TO_REFERENCE')


def fresh_first_anchor(row, reset, run_id, camera_id):
    need(row['run_id'] == run_id and row['sequence_phase'] == 'RUN' and
         row['formal_run_exposure'] is True and row['frame_id'] == 0 and
         row['frame_uid'] == f'{run_id}:RUN:0' and row['frame_uid'] != reset['preflight_frame_uid'] and
         row['phase'] == 'initial_observe' and row['camera_id'] == CAMERA and
         row['camera_numeric_id'] == camera_id and row['source_step'] == row['delivery_step'] == STEP and
         row['source_time_s'] == row['delivery_time_s'] == START_TIME and row['consumer_completed'] is True and
         row['detection_scheduled'] is True and row['frame_dropped'] is False,
         'APPEARANCE_FORMAL_FIRST_FRAME_IDENTITY')
    stamps = [reset['reset_monotonic_ns'], *(row[k] for k in (
        'capture_started_ns','capture_complete_ns','enqueue_ns','inference_started_ns','inference_complete_ns',
        'published_ns','received_ns','used_ns','processing_completed_ns'))]
    need(all(type(n) is int and n > 0 for n in stamps) and stamps == sorted(stamps) and
         stamps[0] < stamps[-1], 'APPEARANCE_FORMAL_FIRST_FRAME_CLOCK')
    return (row['detection_status'] == 'qualified_anchor' and row['accepted_detector_anchor'] is True and
            row['prediction_valid'] is True)


def run(argv, *, step_engine, write_reference, check_stop_deadline):''')
    worker = once(worker, "    preview = locked(p['vision_preview_receipt'])\n", """    preview = locked(p['vision_preview_receipt'])
    appearance_path = locked(p['appearance_config'])
    appearance = json.loads(appearance_path.read_bytes())
    appearance_sha = p['appearance_config']['sha256']
    appearance_gate = read(p['appearance_admission'])
    renderer_sha = json.loads(vcfg.read_bytes())['dependencies']['renderer']['sha256']
    need(p['native_admission']['sha256'] == NATIVE_ADMISSION_SHA and
         appearance['scope'] == 'renderer_only' and appearance['geom_name'] == 'carton_work_support_geom' and
         appearance['model_sha256'] == COLLISION_MODEL and appearance['renderer_sha256'] == renderer_sha and
         appearance['rgba'] == APPEARANCE_REFERENCE,
         'APPEARANCE_REFERENCE_CONTRACT')
    need(appearance_gate['status'] == 'APPEARANCE_STATIC_D0_REFERENCE_PASS' and
         appearance_gate['state_id'] == 'D0' and appearance_gate['rgba'] == APPEARANCE_REFERENCE and
         appearance_gate['qualified_anchor'] is True and appearance_gate['baseline_reproduced'] is True and
         appearance_gate['matrix_complete'] is True and appearance_gate['source_sha256'] == PARENT_SNAPSHOT_SHA and
         appearance_gate['model_sha256'] == COLLISION_MODEL and appearance_gate['reference_sha256'] == REFERENCE_SHA and
         appearance_gate['appearance_config_sha256'] == appearance_sha,
         'APPEARANCE_STATIC_D0_GATE_NOT_MET')
""")
    worker = once(worker, "        initial_actual_snapshot=reference(start_snapshot),recovered_full_state_bit_exact=True,\n",
                  """        initial_actual_snapshot=reference(start_snapshot),recovered_full_state_bit_exact=True,
        appearance_config=p['appearance_config'],static_d0_appearance_admission=p['appearance_admission'],
        first_formal_anchor_gates_execution_only=True,
""")
    worker = once(worker, '    reset_receipt=None\n', '    reset_receipt=None\n    runtime_anchor = None\n')
    worker = once(worker, """            need(observed['detection_status']!='inference_error','OBS_RUN_FROZEN_INFERENCE_ERROR')""", """            need(observed['detection_status']!='inference_error','OBS_RUN_FROZEN_INFERENCE_ERROR')
            validate_appearance(observed, appearance_sha, COLLISION_MODEL, renderer_sha, appearance['condition_id'])""")
    worker = once(worker, """        stop_check()

    def check_finite():""", """        stop_check()
        return observed

    def check_finite():""")
    worker = once(worker, """vision=ObservationVision(out,run_id,model_path,vcfg,mj,preflight_dir=out/'vision_preflight')""",
                  """vision=ObservationVision(out,run_id,model_path,vcfg,mj,preflight_dir=out/'vision_preflight',
                                         appearance_config=appearance_path)""")
    worker = once(worker, """                validate_preflight_frame(first_delivery,run_id,camera)
""", """                validate_preflight_frame(first_delivery,run_id,camera)
                validate_appearance(first_delivery, appearance_sha, COLLISION_MODEL, renderer_sha, appearance['condition_id'])
""")
    worker = once(worker, """            progress=running_started
            acquire()
            while""", """            progress=running_started
            formal_before_motion = acquire()
            accepted = fresh_first_anchor(formal_before_motion, reset_receipt, run_id, camera)
            need(cur_step == writes == 0 and not any(counters.values()) and
                 b64_equal(np,initial_live,integration_state()), 'APPEARANCE_FIRST_FRAME_ALTERED_PHYSICS')
            gate_path = out/'formal_first_anchor_gate.json'
            write_new(gate_path, dict(
                status='PASS' if accepted else 'BLOCKED_NO_QUALIFIED_FORMAL_FIRST_ANCHOR',
                run_id=run_id, frame_id=formal_before_motion['frame_id'], frame_uid=formal_before_motion['frame_uid'],
                detection_status=formal_before_motion['detection_status'],
                source_step=STEP, source_time_s=START_TIME, source_snapshot_sha256=PARENT_SNAPSHOT_SHA,
                model_sha256=COLLISION_MODEL, appearance=formal_before_motion['appearance'], pid=os.getpid(),
                before_any_reference_or_step=True, launch_conditioned_on_fresh_seed=True,
                reference_values_conditioned_on_detector=False, **counters))
            need(accepted,'APPEARANCE_FORMAL_FIRST_FRAME_NO_QUALIFIED_ANCHOR')
            runtime_anchor = formal_before_motion
            while""")
    worker = once(worker, """        same_process_preflight=reference(ready_receipt) if ready_receipt is not None and ready_receipt.is_file() else None,""", """        same_process_preflight=reference(ready_receipt) if ready_receipt is not None and ready_receipt.is_file() else None,
        runtime_anchor_gate=reference(out/'formal_first_anchor_gate.json') if (out/'formal_first_anchor_gate.json').is_file() else None,
        fresh_runtime_anchor=runtime_anchor,actual_physical_trials=int(counters['real_mj_step_calls']>0),
        zero_integration_attempt=counters['real_mj_step_calls']==0,""")
    record(out,[(worker_name,before,worker),(boot_name,boot_before,boot)])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--parent', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    stage(args.parent.resolve(), args.out.resolve())
