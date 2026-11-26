"""Freeze a short recorded-state finger diagnosis; no stepping or source edits."""
import hashlib
import json
import time
from pathlib import Path
import sys

W = Path.cwd(); sys.path.insert(0, str(W))
from simulation_validation.evidence import reference, checked_path, write_new
from simulation_validation.isolation import _storage

C = Path(Path('/tmp/simulation_current_campaign_path').read_text().strip())
P = C/'link_r1252/experiments/gpu_render_task_r1254/physics'
OUT = C/'finger_response_plan_r1259'
assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
assert time.time()+180 < json.loads((C/'deadline_r1236/request.json').read_bytes())['deadline_epoch_sec']
review = json.loads((C/'runtime_review_r1255/results.json').read_bytes())
assert review['cleanup_complete'] and review['simulation_phase_success'] is False
baseline = json.loads((P/'round_00/results.json').read_bytes())
worker = json.loads((P/'worker_results.json').read_bytes())
assert baseline['termination'] == 'FINGER_TRACKING_ERROR'
assert worker['total_physical_steps'] == 107441 and worker['finalization_complete']
analyzed = json.loads((C/'performance_r1257/results.json').read_bytes())['run']['inputs']['trajectory']
assert all(baseline['raw_trajectory'][k] == analyzed[k] for k in ('path','sha256'))
trajectory = Path(baseline['raw_trajectory']['path'])
before = trajectory.stat()
with trajectory.open('rb') as stream:
    offset = max(0, before.st_size-2*1024*1024)
    stream.seek(offset)
    tail = stream.read()
lines = tail.splitlines(keepends=True)
if offset: lines = lines[1:]
selected = []
for raw in lines:
    row = json.loads(raw)
    if 107310 <= row['real_mj_step_calls'] <= 107441:
        assert raw.endswith(b'\n') and row['round_step'] == row['real_mj_step_calls']
        selected.append((row, raw))
assert [r['real_mj_step_calls'] for r,raw in selected] == list(range(107310,107442))
after = trajectory.stat()
assert (after.st_dev,after.st_ino,after.st_size,after.st_mtime_ns) == (before.st_dev,before.st_ino,before.st_size,before.st_mtime_ns)
manifest = json.loads((P/'scene/manifest.json').read_bytes())
assert manifest['state_spec'] == 8191 and manifest['state_size'] == 140
assert manifest['model_sha256'] == '2f7b9f6f3d5226adaa7f3b6eb83c9042592a870ecafd141da13bc647f7a808ea'
snapshot = selected[0][0]
assert snapshot['run_id'] == worker['run_id'] and snapshot['model_sha256'] == manifest['model_sha256']
assert len(snapshot['state']) == 140 and snapshot['hardware_connected'] is False
assert snapshot['measurement']['ctrl'][6:] == [-.025,.025]
events = []
with (P/'production_graph/virtual_execution/events.jsonl').open() as stream:
    for raw in stream:
        row = json.loads(raw)
        if row['event'] == 'actual_gripper_target_received': events.append(row)
assert len(events) == 1 and events[0]['duration_sec'] == .8
event = events[0]
start_ns = event['source_ns']+2_000_000
first = selected[1][0]
# next_command samples the previous state time, then the owner steps 2ms.
pre_first_sim_ns = round((first['simulation_time_sec']-.002)*1e9)
clock_path = P/'production_graph/task_clock/configuration.json'
epoch_ns = json.loads(clock_path.read_bytes())['binding']['source_epoch_ns']
assert epoch_ns > 0
assert epoch_ns+pre_first_sim_ns-start_ns == 50_000_000
assert epoch_ns+round(snapshot['simulation_time_sec']*1e9)-start_ns == 50_000_000
contract = json.loads((P/'production_graph/virtual_feedback_contract.json').read_bytes())
binary = contract['binary']; checked_path(binary)
s,b = _storage(OUT,'ssd'); OUT.mkdir()
(OUT/'recorded_window.jsonl').write_bytes(b''.join(raw for row,raw in selected))
snapshot_ref = write_new(OUT/'checkpoint.json',snapshot)
notes = []
for name in ['r1254_chain_review.md','r1254_finger_guard_contract.md','r1254_gripper_mapping_review.md','r1242_performance_followup.md','r1242_sensor_npz_ab_plan.md','r1236_deadline_readonly_review.md']:
    path = Path('/tmp')/name
    if path.is_file():
        raw = path.read_bytes(); (OUT/name).write_bytes(raw)
        assert (OUT/name).read_bytes() == raw
        notes.append(reference(OUT/name))
plan = dict(schema=1, kind='recorded_finger_response_diagnosis', prepared=True,
    created_utc_ns=time.time_ns(), source_manifest=reference(C/'source_manifest_r1248.json'),
    baseline=reference(P/'round_00/results.json'), worker=reference(P/'worker_results.json'),
    sealed_review=reference(C/'runtime_review_r1255/results.json'), performance=reference(C/'performance_r1257/results.json'),
    scene_manifest=reference(P/'scene/manifest.json'), model=reference(P/'scene/model.xml'),
    checkpoint=snapshot_ref, recorded_window=reference(OUT/'recorded_window.jsonl'),
    source_trajectory=baseline['raw_trajectory'],
    bounded_tail_read=dict(offset=offset,bytes=len(tail),sha256=hashlib.sha256(tail).hexdigest(),
        device=before.st_dev,inode=before.st_ino,size=before.st_size,mtime_ns=before.st_mtime_ns),
    scene_run_id=worker['run_id'], source_step=107310, recorded_last_step=107441,source_clock=reference(clock_path),
    state_spec=8191,state_size=140,source_epoch_ns=epoch_ns,gripper_start_ns=start_ns,
    first_command_elapsed_ns=50_000_000,gripper_event=event,
    original_sdk_binary=binary, original_feedback_contract=reference(P/'production_graph/virtual_feedback_contract.json'),
    original_engineering_stability_criteria=json.loads((P/'configuration_criteria.json').read_bytes())['engineering_stability_criteria'],
    cases=[dict(name='A_original_50Hz_08sec',duration_sec=.8,command_period_steps=10),
           dict(name='B_cadence_500Hz_08sec',duration_sec=.8,command_period_steps=1),
           dict(name='C_duration_50Hz_16sec',duration_sec=1.6,command_period_steps=10)],
    physics_timestep_sec=.002,max_steps_per_case=1000,max_cases=3,max_total_steps=3000,
    max_wall_sec=60,case_horizon_sec=2.,automatic_retry=False,
    baseline_control_and_state_match_required=True,baseline_match_qpos_atol=1e-12,baseline_match_qvel_atol=1e-11,
    first_failure_attribution='compare restored recorded A to its actual 131-step control/state window before interpretation',
    engineering_finger_error_policy='record every step and first original 1mm crossing; observational continuation only, never qualification',
    numerical_joint_range_force_mimic_collision_external_force_and_single_finger_checks='unchanged per-step hard stop',
    acceptance_scope='bounded dynamics diagnosis only; no task/closure/model qualification or full-chain success',
    phase='COMPLIANT_CLOSE', physical_model_changed=False,source_timestamps_preserved=True,
    qpos_writes_after_initialization=False,hardware_connected=False,lift_tested=False,
    complete_task_trials=0,simulation_phase_success=False,notes=notes,storage_binding=b,
    user_timed_pause=reference(C/'deadline_r1236/request.json'))
write_new(OUT/'criteria.json',plan); s.validate(OUT,expected=b)
print(str(OUT))
