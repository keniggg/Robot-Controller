import json,sys,time
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
o=C/'reference_barrier_plan_r1038';s,b=_storage(o,'ssd');o.mkdir()
write_new(o/'criteria.json',dict(schema=1,created_utc_ns=time.time_ns(),
 purpose='finite isolated SDK write barrier candidate; reproduce and fix stable-word keepalive/self-subscription race without weakening original release predicates',
 original_task=reference(C/'link_r1033/experiments/gpu_render_task_r1035/physics/round_00/results.json'),
 original_source=reference(C/'source_manifest_r1029.json'),
 new_factor='opt-in suppression of optional SDK commits only during paired matching PREPARED or RELEASE_PENDING original output gates; actual MuJoCo ctrl hold and every physical step/check retained',
 production_semantics_changed_in_candidate=True,production_files_read_only=True,default_enabled=False,
 invariants=['all SDK words including gripper fixed while barrier active','require already successful actual write; no fake SDK cache freshness or early ACK','no altered source timestamps, original stability/same-wire/freshness/lease expiry predicates','new nonstationary gripper target or attempted physical SDK-word change must reject, never suppress a requested change as success','outside transaction gate original command-rate and keepalive behavior preserved','same-controller-word equality explicitly asserted in local replay','fault/manual/disconnected/mismatched gates do not acquire barrier authority'],
 comparisons=['original same-word write-before-subscription release must reject','candidate no optional write before release must pass identical original release only with fresh actual SDK evidence','ordinary keepalive and release resumption','unwritten, stale, true word drift, gripper drift, moving command, ownership/phase mismatch and expired lease remain rejected'],
 maximum_physical_trials=0,maximum_local_groups=4,timeout_sec_per_group=180,
 future_world_task_requires_passed_local_checks_and_separate_frozen_plan=True,
 sensor_finalization_factor='separate investigation; not part of this primary candidate contrast',
 simulation_phase_success=False,lift_tested=False,storage_binding=b))
(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);print(str(o))
