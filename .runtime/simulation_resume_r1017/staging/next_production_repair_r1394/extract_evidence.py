"""Read-only extraction of retained case07 identity evidence; no replay or ROS."""
from pathlib import Path
from collections import Counter
import hashlib,json
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
P=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/r27_observation_planning_20261102/measurement_identity_replay_20261104_r1')
def ref(f):return dict(path=str(f),sha256=hashlib.sha256(f.read_bytes()).hexdigest())
triage=json.loads((C/'historical_production_triage_r1380/results.json').read_bytes())
case=next(x for x in triage['cases'] if x['case_id']=='case_07')
raw=json.loads((P/'detector_status.json').read_bytes());events=[]
for row in raw:
 d=row['payload'];m=d.get('observation_measurement',{});arr=m.get('appearance_identity') or []
 if isinstance(arr,dict):arr=[arr]
 if not arr:continue
 a=arr[-1];q=a.get('proposal') or {}
 events.append(dict(source_stamp_ns=d['source_stamp_ns'],bag_receive_ns=row['bag_ns'],state=m.get('state'),reason=m.get('reason'),qualified=m.get('qualified'),code=a.get('code'),appearance_match=a.get('appearance_match'),colour_distance=a.get('colour_distance'),shape_distance=a.get('contour_distance'),reference_source_stamp_ns=a.get('reference_source_stamp_ns'),current_source_stamp_ns=a.get('current_source_stamp_ns'),proposal_code=q.get('code'),mutual_ratio_matches=q.get('mutual_ratio_matches'),ransac_inliers=q.get('ransac_inliers')))
acks=[]
for row in json.loads((P/'measurement_acks.json').read_bytes()):
 a=row['payload'];acks.append(dict(bag_receive_ns=row['bag_ns'],**{k:a.get(k) for k in ('participant','state','accepted','qualified','reason','request_id','request_sha256','source_stamps_ns')}))
ex=json.loads((P/'extraction_summary.json').read_bytes());cap=json.loads((P/'capture_first3/summary.json').read_bytes())
paths=[C/'historical_production_triage_r1380/results.json',P/'detector_status.json',P/'measurement_acks.json',P/'measurement_requests.json',P/'extraction_summary.json',P/'capture_first3/summary.json',W/'src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_task.py',W/'src/alicia_grasp_modes/scripts/unknown_tabletop_perception.py',W/'src/alicia_grasp_modes/src/alicia_grasp_modes/arrival_dense_identity.py',W/'src/alicia_grasp_modes/src/alicia_grasp_modes/arrival_orb_proposal.py']
report=dict(schema=1,kind='next_production_repair_readonly_evidence',selected_issue='supplemental_arrival_identity_not_qualified',case_id='case_07',record_id=case['record_id'],candidate1382_covers_issue=False,distinct_failed_attempts_for_selected_issue=1,rejected_processed_frames=len(events),original_terminal=case['original_terminal']['failure_reason']['verbatim_preview'],actual_rejection_counts=dict(Counter(x['reason'] for x in events)),actual_proposal_counts=dict(Counter(x['proposal_code'] for x in events)),actual_top_level_counts=dict(Counter(x['code'] for x in events)),rejections=events,measurement_acks=acks,measurement_request=cap['measurement_request'],exact_historical_reexecution_possible=False,missing_evidence={k:ex.get(k) for k in ('first_arrival_exact_rgbd_available','arrival_mask_available','arrival_mask_reconstructable_from_exact_source','reference_rgb_depth_online_hashes_directly_recorded','limitations','rejected_source_image_intersections')},diagnostic_nearby_source_is_not_original_rejected_source=True,nearby_offset_ns=ex['diagnostic_offset_from_first_arrival_ns'],nearby_first3_stage_results=cap['reports'],safe_algorithm_fix_identified=False,diagnostic_taxonomy_issue='evaluate_appearance uses HOMOGRAPHY_SOURCE_BINDING_MISMATCH for proposal=None as well as an actually wrong digest or source; None is expected after ORB has <4 mutual matches. This code alone is not evidence of a bad lease or cache.',other_repeated_family_already_changed={'cases':['case_02','case_06','case_09'],'source_freshness':'Current source snapshot runs after contract validation and preserves deadlines; source-admission operands are audited. case02 release predates this code.','transaction_configuration':'4-second timeout was already restored to original 2-second configuration.','dispatch_timing':'Current contract proof cache and r28 cold/warm source-backed tests already cover repeated geometry costs; historical exact guard operands and complete R2 contract remain missing.'},refs=[ref(f) for f in paths],scope=dict(readonly_evidence_extraction=True,raw_bags_read=False,source_changes=False,tests_run=False,ros_services=False,physics_started=False,hardware_connected=False,acceptance_claimed=False))
print(json.dumps(report,ensure_ascii=False,indent=2))
