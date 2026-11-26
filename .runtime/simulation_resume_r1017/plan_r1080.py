import sys,time
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');p=C/'link_r1069/experiments/gpu_render_task_r1071/physics';o=C/'render_phase_trace_plan_r1080';s,b=_storage(o,'ssd');o.mkdir()
write_new(o/'criteria.json',dict(created_utc_ns=time.time_ns(),purpose='one finite zero-physics replay of 40 original states to diagnose a claimed render job without response',
 original_review=reference(C/'runtime_review_r1073/results.json'),original_sensor=reference(p/'sensor_process/parent_results.json'),original_frame39_request=reference(p/'render_channel/000039/request.json'),
 windows_user_receipt=dict(failure='TimeoutError: The read operation timed out',frames=39,wall_sec=134.86000000000058,worker_frame39_phase_not_recorded=True,source='explicit user read-only Windows Codex receipt'),
 factor='opt-in Ubuntu-only bounded HTTP phase tracing; preserve all protocol bytes, response headers, 5s socket and original 120s first/2s warm frame deadlines',
 trace_phases=['authenticated route entry','job claim and response write begin/end','POST declared body read begin/end','result-store begin/end','response write begin/end','bounded exception type and phase'],
 trace_security=['never Authorization/token/access/header dump/request body/image payload','known route names and validated current frame identity only','independent trace lock; never wait on Store lock for logging','bounded events/file size; omitted or failed trace cannot claim completeness','default off; no additional per-event fsync'],
 historical_states=dict(original_frames=list(range(40)),state_bytes_model_assets_epoch_and_source_stamps_preserved=True,fresh_communication_session_and_monotonic_wait_only=True),
 maximum_history_sessions=1,max_frames=40,lifetime_sec=300,physical_steps=0,maximum_full_tasks=0,
 windows_four_files_unchanged=True,no_worker_install_or_restart=True,no_old_session_retry=True,
 pass_scope='transport diagnostic only; neither grasp, realtime nor optical requalification',simulation_phase_success=False,lift_tested=False,storage_binding=b))
(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);print(str(o))
