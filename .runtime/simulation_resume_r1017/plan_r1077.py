import sys,time
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');o=C/'conditional_shifted_plan_r1077';s,b=_storage(o,'ssd');o.mkdir()
write_new(o/'criteria.json',dict(created_utc_ns=time.time_ns(),purpose='finite conditional continuation of the recorded contact planning component while Windows frame return is separately diagnosed',
 recorded_plan=reference(C/'contact_baseline_plan_r1060/criteria.json'),prior_replay=reference(C/'contact_baseline_checks_r1066/results.json'),inputs=reference(C/'contact_baseline_inputs_r1061/controller_binding.json'),
 queries=reference(C/'link_r1048/experiments/gpu_render_task_r1050/physics/production_graph/native_moveit/queries.jsonl'),
 native_provenance=reference(C/'link_r1048/experiments/gpu_render_task_r1050/physics/production_graph/native_moveit/provenance.json'),
 source_manifest=reference(C/'source_manifest_r1066.json'),
 controls='replay original sequence8739 under exact original native build/model/parameters/seed; serialized nominal must equal 9783e174d05e13b74edd85d78c086737642e6760b6864aafe8a2e5fdb9a279c6 before any new shifted query',
 factor='construct shifted path with original compensate_cartesian_path from original pre-compensation Cartesian sequence8661 and frozen source-bias model; change only retime request path, then preserve original full geometry/speed checks',
 maximum_native_queries=2,maximum_cartesian_searches=0,absolute_wall_sec=180,physical_steps=0,network_requests=0,
 invariants=['no new source measurement or provider ownership manufactured','original metadata/time/retime scaling/scene/FK/speed/collision parameters unchanged','new shifted result explicitly conditional computation, never recorded history','on nominal byte mismatch stop before shifted query; retain every result','runtime implementation unchanged and no actual motion authority'],
 real_time_or_hardware_or_world_grasp_accepted=False,simulation_phase_success=False,lift_tested=False,storage_binding=b))
(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);print(str(o))
