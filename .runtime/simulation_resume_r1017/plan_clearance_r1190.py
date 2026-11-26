import json,sys,time,shutil
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path(Path('/tmp/simulation_current_campaign_path').read_text().strip());out=C/'speed_clearance_plan_r1190';s,b=_storage(out,'ssd');out.mkdir()
write_new(out/'criteria.json',dict(schema=1,created_utc_ns=time.time_ns(),authorization=reference(C/'simulation_speed_plan_r1164/authorization.json'),source_manifest=reference(C/'source_manifest_r1170.json'),failed_runtime=reference(C/'runtime_review_r1188/results.json'),freeze='same R1187 actual sensor plan, stationary reference, support plane and selected path; no new route or scene',maximum_diagnostic_parameter_variants=3,variants=[dict(label='retained_original_speed_control',velocity_scaling=.2,joint346_cap_rad_s=.02),dict(label='single_half_speed_candidate',velocity_scaling=.4,joint346_cap_rad_s=.04),dict(label='reproduce_4x_guard_rejection',velocity_scaling=.8,joint346_cap_rad_s=.08)],retained=['all geometric and stopping clearance checks','native stopping duration and source acceleration','controller tracking tolerances','physical model','SDK quantization','actual perception source'],maximum_complete_task_entries=0,physical_steps=0,automatic_parameter_search=False,automatic_retry=False,hardware_connected=False,lift_tested=False,scope='source-bound deterministic stopping and geometry diagnostic; never motion authority',storage_binding=b))
s.validate(out,expected=b);print(str(out))
