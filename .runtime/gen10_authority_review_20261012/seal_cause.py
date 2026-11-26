from pathlib import Path
import hashlib
import json

W=Path(__file__).resolve().parents[2]
S=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_frozen_no_skin_20261012T021050Z')
R=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/grasp_records/20261012T131015.007765Z_ca31b008d8ab4f9aa749a6c9ef9032a5')
out=S/'gen10_analysis/authority_revocation_independent'
e=json.loads((out/'closed_events.json').read_text())
m=json.loads((R/'manifest.json').read_text())
verified=[]
for f in m['files']:
 p=R/f['path'];sha=hashlib.sha256(p.read_bytes()).hexdigest()
 assert sha==f['sha256'] and p.stat().st_size==f['size_bytes']
 verified.append(dict(path=f['path'],sha256=sha,size_bytes=p.stat().st_size))
attempt=e['initial_preflight_attempts'][-1]
assert attempt['final_event']=='TARGET_GEOMETRY_INVALID'
assert len(attempt['geometry_invalidations'])==1 and not attempt['plan_invalidations']
g=attempt['geometry_invalidations'][0]
assert g['reason'].startswith('TARGET_PROCESSING_PENDING:')
assert not any(row.get('state') in ('COMPLIANT_CLOSE','HOLDING','SUCCESS','LIFT_OBJECT') for row in e['events'])
pending=e['pending_geometry'][0]
c=pending['payload']['station_compute_wait']
source_paths=['src/alicia_flexible_grasp_supervisor/scripts/grasp_task_node.py',
 'src/alicia_grasp_modes/scripts/mode_aware_grasp_task.py',
 'src/alicia_grasp_modes/src/alicia_grasp_modes/station_compute_wait_task.py',
 'src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_task.py',
 'src/alicia_grasp_modes/src/alicia_grasp_modes/initial_preflight_task.py',
 'src/alicia_grasp_modes/src/alicia_grasp_modes/initial_preflight_attempt.py']
report=dict(schema=1,passed=True,scope='independent_closed_GEN10_authority_revocation_cause',
 conclusion='Supplemental handoff discarded the registered station isolation context before its asynchronous ACK. A later bound old-station TARGET_PROCESSING_PENDING geometry message fell through the actual ModeAware callback to the base invalid-geometry revocation. The diagnostic phrase hard safety event is generic and is not proof of a physical safety incident.',
 record=str(R),record_result='failure',recorder_closed=True,files_verified=verified,
 source_sha256={p:hashlib.sha256((W/p).read_bytes()).hexdigest() for p in source_paths},
 evidence_sha256={'closed_events.json':hashlib.sha256((out/'closed_events.json').read_bytes()).hexdigest()},
 no_close_evidence=dict(task_state_absent=['COMPLIANT_CLOSE','HOLDING','SUCCESS','LIFT_OBJECT'],
  physical_submissions=attempt['submissions'],freeze_count=attempt['freeze_count']),
 control_state_changes=e['state_changes'],
 decisive_attempt=dict(final_event=attempt['final_event'],final_revoked=attempt['final_revoked'],
  geometry_invalidation_source_ns=g['source_ns'],geometry_invalidation_track=g['track_id'],
  geometry_invalidation_reason_prefix='TARGET_PROCESSING_PENDING',plan_invalidation_count=0),
 timeline=[
  dict(event='next session publication source',ns=1791810679307444334),
  dict(event='remote callback entry log',ns=1791810679333055000),
  dict(event='remote work drain begin log',ns=1791810679342370000),
  dict(event='old station geometry deadline',ns=c['geometry_deadline_ns']),
  dict(event='pending geometry source',ns=pending['source_ns']),
  dict(event='pending geometry recorder receipt',ns=pending['bag_ns']),
  dict(event='remote work drain end log',ns=1791810680189860000),
  dict(event='task admitting supplemental view state source',ns=1791810680211334466),
  dict(event='matching next view ACK recorder receipt',ns=1791810680396349906),
  dict(event='task failed source',ns=1791810680499606370),
  dict(event='execution slot released source',ns=1791810680504339694),
  dict(event='first perception loss observed (watch)',ns=1791810680526183843),
  dict(event='first actual TARGET_LOST plan recorder receipt',ns=1791810680549952030)],
 pending_contract=dict(source_ns=c['source_ns'],geometry_deadline_ns=c['geometry_deadline_ns'],
  identity_deadline_ns=c['identity_deadline_ns'],phase_deadline_ns=c['phase_deadline_ns'],
  session_deadline_ns=c['session_deadline_ns'],
  recovery_chain_source_ns=[x['source_ns'] for x in pending['payload']['station_compute_recovery_chain']],
  same_target_track='g1-t4',offered_source_after_next_session_publication=True),
 code_path=[
  'StationComputeWaitTaskMixin._observe_return_publish validates old authority, then _station_task_disarm clears record/proven contracts before ObserveReturnTask._observe_return_publish waits for ACK.',
  'ModeAwareGraspTaskNode.target_geometry_cb asks _station_compute_task_geometry. The disarmed task has no live record; absent a prior requalification tombstone this returns False.',
  'Initial-preflight callback cannot treat station_compute_wait payload as its unrelated initial_preflight token. It records the event and passes it to original GraspTaskNode.target_geometry_cb.',
  'Original target_geometry_cb accepts current source ordering, sees valid=False, sets _execution_authority_revoked=True and _last_execution_plan_event=TARGET_GEOMETRY_INVALID.',
  'After ACK/admit, _invoke_plan_bound_action revalidates old frozen authority and correctly refuses to reset a revoked authority by freezing the new view.',
  'Failure retires planning phase. Perception subsequently reports station_compute_retirement_context_changed; this later TARGET_LOST is a consequence, not the first trigger.'
 ],
 all_revocation_setter_categories=[
  'target_geometry_cb: current invalid geometry, or valid geometry fails track/frame/finiteness/association bound.',
  'grasp6d_plan_cb: fresh valid replacement with changed track, or invalid rich plan while frozen unless original narrow occlusion exception applies.',
  '_clear_grasp6d_authority: clears current authority and revokes an existing frozen plan; called by validation failures, station retirement and mode reset.',
  'stop_cb: explicit execution cancellation revokes frozen authority.',
  '_validate_bound_plan_locked: frozen/supplied plan fails integrity validation, serialization or frozen digest comparison.',
  '_maybe_rebind_near_field_grasp6d_plan: after-freeze contact handoff exception revokes the new bound plan.',
  'InitialPreflightTaskMixin._initial_preflight_abort: invalid initial token/authority/context revokes initial preflight.',
  'StationComputeWaitTaskMixin._station_task_retire invokes _clear_grasp6d_authority for real owner/epoch/manual/pose/camera/identity-clock/proof failures.'
 ],
 fix_constraints=[
  'Keep early disarm and the existing post-ACK authority validation. Never reset revocation or ignore every invalid/pending message.',
  'Quarantine only a validated old-station pending notification inside a bounded exact supplemental transition, allowing only proven same-binding successors when required by the recorded recovery chain.',
  'Notification source can be newer than handoff start; any successor proof is identity-only and cannot restore geometry, authorize movement or renew a deadline.',
  'Any stop/manual/epoch/target/selection/config/deadline change must end the transition and remain rejected by original guards.',
  'Actual recorded offered source is 36.278009 ms after next-session source, so exact known-source-only handling needs a verified recovery-parent path rather than a broad pending exception.'
 ],
 limitations=[
  'No physical safety event is indicated by the observed non-temperature control states; this does not assert that every possible unrecorded hardware event is impossible.',
  'No live ROS, action, parameter mutation or temperature query occurred. Closed bag was checked with lsof before read.',
  'Automatic approval review rejected two broader offline extraction attempts (unproven actuation_status schema, then rosout_agg). Both were removed; final extraction uses only explicit non-temperature topics.',
  'No implementation or production change is included in this cause report.'
 ])
(out/'result.json').write_text(json.dumps(report,indent=2,ensure_ascii=False)+'\n')
print(json.dumps(dict(path=str(out/'result.json'),sha256=hashlib.sha256((out/'result.json').read_bytes()).hexdigest(),files_verified=len(verified)),indent=2))
