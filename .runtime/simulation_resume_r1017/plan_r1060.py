import sys,time
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');p=C/'link_r1048/experiments/gpu_render_task_r1050/physics';o=C/'contact_baseline_plan_r1060';s,b=_storage(o,'ssd');o.mkdir()
write_new(o/'criteria.json',dict(created_utc_ns=time.time_ns(),
 purpose='finite recorded-input counterexample for contact geometry validation using a planned waypoint as actual stationary controller hold',
 world=reference(p/'round_00/results.json'),review=reference(C/'runtime_review_r1052/results.json'),
 queries=reference(p/'production_graph/native_moveit/queries.jsonl'),publications=reference(p/'production_graph/results.json'),
 source_manifest=reference(C/'source_manifest_r1057.json'),
 exact_retimed_trajectory_sha256='9783e174d05e13b74edd85d78c086737642e6760b6864aafe8a2e5fdb9a279c6',
 factor='correct the declared baseline role only: fresh actually observed stationary wire controller state, mapped to physical coordinates with the original frozen source-bias model for nominal geometry; wire state for compensated geometry',
 production_files_read_only=True,isolated_opt_in_candidate_only=True,
 invariants=['preserve retimed trajectory bytes, all waypoint derivatives, timing, geometry, collision margins and speed limits','do not zero a planner acceleration or loosen the stationary predicate','original actual controller velocity and acceleration must be zero; original freshness/names/epoch/model/sample binding retained','mapped baseline must match nominal accepted start; wire baseline must match compensated SDK start','unmatched/stale/moving actual controller or altered source model remains rejected','ordinary source/default path unchanged'],
 required_comparisons=['exact recorded trajectory + original planned-point baseline reproduces stationary rejection','same trajectory + original observed stationary hold in correct coordinates passes baseline checks and all reconstructible original continuous checks','true controller movement, stale/mismatched state, real collision/velocity violations remain refused','constructed different biases/path starts demonstrate reusable mapping without hardcoded scene or candidate numbers'],
 maximum_groups=4,timeout_sec_per_group=180,physical_steps=0,network_requests=0,
 geometry_acceptance_requires_original_scene_and_fk_or_explicitly_remains_unevaluated=True,
 future_world_trial_requires_component_passes_and_new_separate_single_trial_plan=True,
 automatic_retry=False,simulation_phase_success=False,lift_tested=False,storage_binding=b))
(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);print(str(o))
