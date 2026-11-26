"""Freeze a single bounded terminal-handoff factor before application."""
import json
from pathlib import Path
import shutil
import sys
import time

W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path(Path('/tmp/simulation_current_campaign_path').read_text().strip())
out=C/'endpoint_exit_plan_r1280';proposal=Path('/tmp/endpoint_exit_candidate_1280')
manifest=C/'source_manifest_r1263.json';old=json.loads(manifest.read_bytes())
assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
assert time.time()+1800 < json.loads((C/'deadline_r1236/request.json').read_bytes())['deadline_epoch_sec']
for p,h in old['canonical_source_sha256'].items():assert reference(p)['sha256']==h,p
review=json.loads((C/'runtime_review_r1275/results.json').read_bytes())
assert review['cleanup_complete'] and review['simulation_phase_success'] is False
assert [k for k,v in review['checks'].items() if v is not True]==['graph_completed_without_transport_failure']
assert len(review['checks'])==27
q=json.loads((C/'simulation_speed_requalification_r1194/qualification/qualification.json').read_bytes())
assert len(q['binding']['sources'])==43
for p,h in q['binding']['sources'].items():assert reference(p)['sha256']==h,p
allowed={str(W/'simulation_validation'/n) for n in ('a_physics_run.py','a_physics_worker.py','production_sensor_graph.py','graph_process.py')}
proposed=[];changed=[];added=[]
for p in sorted((proposal/'simulation_validation').glob('*.py')):
    target=W/'simulation_validation'/p.name;r=reference(p)
    if str(target) in old['canonical_source_sha256']:
        if r['sha256']!=old['canonical_source_sha256'][str(target)]:
            assert str(target) in allowed,'unreviewed runtime/model source change: '+p.name
            changed.append(str(target))
    else:
        assert p.name.startswith('test_closure_endpoint_') or p.name=='closure_endpoint_handoff.py',p.name
        added.append(str(target))
    proposed.append((p,target,r))
assert set(changed)==allowed and added
s,b=_storage(out,'ssd');out.mkdir();(out/'before').mkdir();(out/'proposal').mkdir()
file_records=[]
for original,target,r in proposed:
    destination=out/'proposal'/original.name;destination.write_bytes(original.read_bytes())
    assert reference(destination)['sha256']==r['sha256']
    if str(target) in old['canonical_source_sha256']:
        before=out/'before'/original.name;before.write_bytes(target.read_bytes())
        assert reference(before)['sha256']==old['canonical_source_sha256'][str(target)]
    file_records.append(dict(target=str(target),proposal=reference(destination),previous_sha256=old['canonical_source_sha256'].get(str(target))))
notes=[]
for name in ['r1274_chain_review.md','r1274_terminal_handoff_contract_review.md','r1274_deadline_readonly_review.md']:
    p=Path('/tmp')/name
    if p.is_file():
        (out/name).write_bytes(p.read_bytes());notes.append(reference(out/name))
write_new(out/'criteria.json',dict(schema=1,created_utc_ns=time.time_ns(),previous_manifest=reference(manifest),
    previous_task_review=reference(C/'runtime_review_r1275/results.json'),
    previous_endpoint=reference(C/'link_r1272/experiments/gpu_render_task_r1274/physics/production_graph/closure_phase/endpoint_request.json'),
    previous_original_runner_result_preserved=True,previous_physical_closure_not_relabelled_as_normal_shutdown=True,
    only_new_runtime_factor='bounded actual-source no-lift terminal handshake and classification of its authenticated expected control stop',
    optional_flag='closure_endpoint_handshake_candidate',default_enabled=False,
    source_step_ns=2000000,original_message_delay_ns=2000000,
    drain_period_source='original VirtualExecution.command_period (50Hz)',maximum_extra_actual_steps=10,
    source_drain_limit_ns=20000000,anchor='first owner observed pending, with separate original request stamp',
    real_physics_only_advances_clock=True,message_bytes_stamps_success_unchanged=True,
    hold_only_original_decoded_eight_axis_ctrl=True,all_existing_per_step_checks_unchanged=True,
    inactive_grasp_state_and_task_event_actual_delivery_required=True,
    bind_initial_entry_plan_and_replanned_closure_plan_to_same_invocation=True,
    no_lift_or_new_action_allowed=True,deadline_and_original_stalled_source_watchdog_unchanged=True,
    task_state_schedule_source_unchanged=True,closure_phase_adapter_source_unchanged=True,
    expected_stop_preserves_original_exception_traceback=True,other_exceptions_remain_fatal=True,
    source_scopes='one explicitly qualified virtual physical-clock complete closure task; no standalone model/production authority',
    proposed_files=file_records,changed_sources=changed,added_sources=added,
    required_negative_controls=['default off','wrong caller/epoch/stage/active/success/invocation/plan/event/sequence',
        'ack before delivery or missing ack','service-response race stays bounded','duplicate acknowledgement idempotent',
        'changed control or new action/lift','ten-step expiry','unexpected task return/attempt failure','arbitrary exception and nonqualified endpoint remain fatal'],
    maximum_complete_task_entries=1,automatic_retry=False,no_scene_or_path_search=True,
    scene=reference(C/'rectangular_box_r873/box/world.json'),
    initial_scene=reference(C/'rectangular_box_r873/box/catalog/centered_004/results.json'),
    parameters=reference(C/'simulation_speed_parameters_r1192/derived_parameters.json'),
    input_fault=reference(C/'transient_depth_speed_plan_r1181/fault.json'),
    retained_dynamic_finger_policy=reference(C/'finger_policy_plan_r1262/criteria.json'),
    retained_finger_checks=reference(C/'finger_policy_checks_r1264b/results.json'),
    model_qualification=reference(C/'simulation_speed_requalification_r1194/qualification/qualification.json'),
    qualification_sources_unchanged=43,qualification_reexecuted=False,
    hardware_connected=False,lift_tested=False,production_source_read_only=True,real_time_performance_accepted=False,
    original_task_success_never_fabricated=True,simulation_phase_success=None,
    timed_pause_request=reference(C/'deadline_r1236/request.json'),notes=notes,storage_binding=b))
s.validate(out,expected=b);print(out)
