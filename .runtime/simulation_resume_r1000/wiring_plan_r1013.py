import sys,time
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');o=C/'actuation_wiring_r1013';s,b=_storage(o,'ssd');o.mkdir()
write_new(o/'criteria.json',dict(at_utc_ns=time.time_ns(),candidate_plan=reference(C/'actuation_candidate_plan_r1011/criteria.json'),checks=reference(C/'actuation_candidate_checks_r1012/results.json'),baseline=reference(C/'runtime_review_r1008/results.json'),factor='explicit isolated --actuation-response-candidate option; only generated actuation header probe-admission predicate differs; default remains original',maximum_complete_task_entries=1,task_horizon_sim_sec=360,outer_real_watchdog_sec=1700,model_speed_contact_limits_and_scene_fixed=True,original_production_files_read_only=True,clock_policy_unchanged=True,automatic_retry=False,hardware_connected=False,lift_tested=False,storage_binding=b))
for name in ['a_physics_run.py','a_physics_worker.py','production_sensor_graph.py','virtual_feedback.py']:(o/(name+'.before')).write_bytes((W/'simulation_validation'/name).read_bytes())
print('R1013 scoped wiring and one-runtime contrast frozen')
