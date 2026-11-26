import sys,time,json
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
assert json.loads((C/'render_shutdown_history_r1095/results.json').read_bytes())['transport_diagnostic_passed']
assert json.loads((C/'render_phase_trace_checks_r1084/results.json').read_bytes())['all_passed']
assert json.loads((C/'render_shutdown_checks_r1094/results.json').read_bytes())['all_passed']
o=C/'runtime_plan_r1097';s,b=_storage(o,'ssd');o.mkdir()
prior=json.loads((C/'runtime_plan_r1067/criteria.json').read_bytes());prior.update(created_utc_ns=time.time_ns(),authorization=reference(C/'resume_r1083/authorization.json'),previous_world_failure=reference(C/'runtime_review_r1073/results.json'),previous_plan=reference(C/'runtime_plan_r1067/criteria.json'),source_manifest=reference(C/'source_manifest_r1094.json'),maximum_complete_task_entries=1,http_phase_trace=True,http_trace_checks=reference(C/'render_phase_trace_checks_r1084/results.json'),history_trace_diagnostic=reference(C/'render_shutdown_history_r1095/results.json'),only_new_factor='Ubuntu-only bounded HTTP phase tracing; retain all physical and application factors from R1071, including the yet-unexercised contact geometry baseline correction',post_task_render_stop_factor='only signal uniquely bound serve PID, preserve bwrap/launcher until all summaries; never changes a physical step',post_task_render_stop_checks=reference(C/'render_shutdown_checks_r1094/results.json'),http_trace_coverage='first 4096 events/2MiB, cap incomplete and cannot claim all-task HTTP coverage',historical_diagnostic_does_not_prove_original_failure_root_cause=True,component_checks=reference(C/'contact_baseline_checks_r1066/results.json'),conditional_shifted_component=reference(C/'conditional_shifted_checks_r1079/results.json'),automatic_retry=False,no_scene_search=True,windows_four_sources_unchanged=True,production_source_read_only=True,simulation_phase_success=False,storage_binding=b)
write_new(o/'criteria.json',prior);(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);print(str(o))
