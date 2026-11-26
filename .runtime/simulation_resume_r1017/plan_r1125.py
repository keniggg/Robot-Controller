import sys,time,json
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
o=C/'post_commit_stationary_plan_r1125';s,b=_storage(o,'ssd');o.mkdir()
P=C/'link_r1114/experiments/gpu_render_task_r1116/physics'
write_new(o/'criteria.json',dict(created_utc_ns=time.time_ns(),authorization=reference(C/'resume_r1124/authorization.json'),previous_review=reference(C/'runtime_review_r1117/results.json'),previous_source_manifest=reference(C/'source_manifest_r1111.json'),reference_events=reference(P/'production_graph/virtual_execution/physical_reference/events.jsonl'),hypothesis='barrier resumes same-word SDK write after400ms gap; original250ms adjacency resets SDK stability; ARM stationary=false despite evidence/pending true',
 candidate='default-off isolated node-instance prepare method derivative; after original commit wait for actual paired ACTIVE_IDLE fresh post-COMMIT SDK receipts and original stationary/pending evidence, then retain original controller check',
 only_new_factor='post-COMMIT original-evidence reconfirmation before action envelope creation',
 bound='original strict_execution_controller_sync_timeout_sec, capped by unchanged lease local deadline and already fixed trajectory start; no deadline or start extension',
 preserved=['production bytes','Windows four reviewed sources','original core ARM predicates','250ms continuity gap and300ms stability minimum','source stamps','same words and physical mapping','same scene/fault/seed','same controller speed/physics parameters','every physical step checks','existing PREPARED/RELEASE_PENDING optionalwrite barrier','ordinary ACTIVE_IDLE keepalive resumes','real source time advances only by mj_step','30s graph resource wait with original3s overruns separately reported'],
 counterexamples=['recorded post-COMMIT stable loss','post-COMMIT receipt required before accepting old stablecache','genuine restabilization','binding/epoch/owner change','changed SDK words','gate/phase fault','stale/future/missing receipts','pending incomplete','stationary false','expired lease/fixed trajectory start reached','controller recheck fails','candidate disabled or outside qualified scope'],
 maximum_complete_task_entries=1,automatic_retry=False,no_scene_search=True,physical_acceptance='three or more original supplemental actions, fresh RGB-D replan, measured pregrasp/descent and actual bilateral loaded closure with exact closed plan',simulation_phase_success=False,real_time_accepted=False,lift_tested=False,hardware_authorized=False,storage_binding=b))
(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);print(str(o))
