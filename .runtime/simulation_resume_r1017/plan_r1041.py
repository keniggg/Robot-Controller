import sys,time
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');o=C/'finalization_plan_r1041';s,b=_storage(o,'ssd');o.mkdir()
write_new(o/'criteria.json',dict(schema=1,created_utc_ns=time.time_ns(),
 purpose='separate bounded post-physics durable record sealing from frame and action deadlines',
 previous_sensor=reference(C/'link_r1033/experiments/gpu_render_task_r1035/physics/sensor_process/parent_results.json'),
 primary_rejection=reference(C/'link_r1033/experiments/gpu_render_task_r1035/physics/round_00/results.json'),
 factor='process RGB-D post-step finalization contract only; successful per-file/per-directory fsync progress, 15s without completed work, 60s absolute sealing ceiling',
 limits_are_declared_resource_budgets_not_calibrated_hardware_latency=True,
 total_task_wall_budget_sec=1700,process_rgbd_closing_reserve_sec=60,previous_closing_reserve_sec=10,
 physical_wall_window_reduced_sec=50,ordinary_nonprocess_entry_unchanged=True,
 invariants=['no new mj_step after owner completion marker','no new capture after drained EOF; preserve original first/warm frame deadlines 120/2s','run_id, owned sensor PID and fixed owner real_steps binding; progress counts only after successful fsync','unchanged bytes plus every original file and directory still fsynced','no progress or absolute limit remains a failure; never sealed success','camera close failure and graph close failure saved separately without overwriting primary world termination; missing original historical summaries remain missing'],
 component_comparisons=['existing closed spool refresh timing with no content mutation; partially synced history is not a cold upper bound','constructed successful completed-work progress may exceed15s total but not60s','frozen progress/stale or wrong owner/extra physics/future clock/absolute expiry rejected','fsync failure must remain failure; complete world summary retained with independent cleanup failure'],
 maximum_component_groups=4,maximum_physical_trials=0,timeout_sec_per_group=180,
 future_world_trial_requires_component_passes_and_separate_frozen_plan=True,
 production_files_read_only=True,simulation_phase_success=False,lift_tested=False,storage_binding=b))
(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);print(str(o))
