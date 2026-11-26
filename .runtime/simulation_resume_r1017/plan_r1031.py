import sys,time,json
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import write_new,reference
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');o=C/'runtime_plan_r1031';s,b=_storage(o,'ssd');o.mkdir()
assert json.loads((C/'render_cold_r1030/results.json').read_bytes())['result']['one_frame_delivered']
write_new(o/'criteria.json',dict(at_utc_ns=time.time_ns(),resume=reference(C/'resume_r1017/authorization.json'),candidate_plan=reference(C/'candidate_axis_plan_r1020/criteria.json'),candidate_checks=reference(C/'candidate_axis_checks_r1021/results.json'),startup_failure=reference(C/'startup_interruption_review_r1025/results.json'),component_transport=reference(C/'render_cold_r1030/results.json'),transport_checks=reference(C/'scene_connection_checks_r1029/results.json'),source_manifest=reference(C/'source_manifest_r1029.json'),maximum_complete_task_entries=1,factor='actual-world candidate confirmation logic; cold scene transport separately verified with unchanged model/state/stamp and explicit setup connection close',scene_seed_model_speed_and_physics_unchanged=True,task_clock='physics',simulated_horizon_sec=360,outer_wall_sec=1700,automatic_retry=False,stop_on_first_failure=True,hardware_connected=False,lift_tested=False,storage_binding=b))
(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);print('R1031 one actual task frozen after independent historical transport pass')
