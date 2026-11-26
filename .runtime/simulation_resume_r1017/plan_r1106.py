import sys,time,json
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
from simulation_validation.batch import resources
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');o=C/'graph_ipc_budget_plan_r1106';s,b=_storage(o,'ssd');o.mkdir()
assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
P=C/'link_r1099/experiments/gpu_render_task_r1101/physics';failure=json.loads((P/'production_graph_process/timeout_024190.capture.json').read_bytes());assert failure['original_timeout_sec']==3 and failure['operation']=='next_command'
value=dict(created_utc_ns=time.time_ns(),authorization=reference(C/'resume_r1083/authorization.json'),previous=reference(C/'runtime_review_r1103/results.json'),timeout=reference(P/'production_graph_process/timeout_024190.capture.json'),signal_stack=reference(P/'production_graph_process/timeout_signal_thread.txt'),request=reference(P/'production_graph_process/timeout_024190.request.json'),cpu_samples=reference(C/'runtime_load_r1102/samples.jsonl'),data_cleanup=reference(C/'stop_data_r1105/results.json'),
 purpose='one finite independent source-time functional-chain contrast; original 3s graph adapter real-time watchdog exceedances reported separately',
 factor='only explicit qualified graph direct IPC per-step host wall budget from default3 to opt-in30sec; no old request/session retry',
 choices_sec=[3.,30.],default_sec=3.,selected_sec=30.,startup_graph_budget_sec=120.,graph_close_budget_sec=15.,outer_wall_sec=1700.,physical_wall_window_sec=1640.,sealing_reserve_sec=60.,
 maximum_complete_task_entries=1,automatic_retry=False,no_scene_search=True,same_scene_inputs_noise_seed_initial_state_camera_model_speed_controller=True,
 physical_state_does_not_advance_while_parent_waits=True,physics_single_owner=True,control_commits_only_after_original_response_validation=True,
 original_source_stamps_and_source_time_limits_unchanged=True,original_response_index_sequence_error_validation_unchanged=True,original_geometry_feedback_per_step_checks_unchanged=True,
 windows_sources_render_deadlines_and_prediction_bounds_unchanged=True,production_source_read_only=True,
 caution='signal stack is captured after timeout; main waiting next frame does not prove response met3s. Bulk trace truncated at100threads. Do not label original algorithm or GIL as proven root cause.',
 acceptance='new actual supplemental-view through bilateral loaded closure with original physical and same-plan predicates; >3s adapter waits are real-time shortfalls, not a realtime pass',lift_tested=False,hardware_connected=False,simulation_phase_success=False,resources=resources(),storage_binding=b)
write_new(o/'criteria.json',value);(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);print(str(o))
