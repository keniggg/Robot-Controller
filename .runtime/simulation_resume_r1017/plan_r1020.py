import sys,time
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import write_new,reference
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');o=C/'candidate_axis_plan_r1020';s,b=_storage(o,'ssd');o.mkdir()
write_new(o/'criteria.json',dict(at_utc_ns=time.time_ns(),counterexample=reference(C/'multiaxis_counterexample_r1019/results.json'),baseline_candidate=reference(C/'actuation_candidate_checks_r1012/results.json'),factor='use the same axis qualification for starting a confirmed re-probe, initializing its eligible-axis vector, and admitting later axes; leave already eligible active axes and deadline unchanged',maximum_constructed_sequences=3,maximum_recorded_replays=1,maximum_complete_task_entries=1,thresholds_or_physics_changes=False,initial_pending_behavior_unchanged=True,production_files_writable=False,automatic_retry=False,storage_binding=b))
for n in ['actuation_response_candidate.py','test_actuation_response_candidate.py']:(o/(n+'.before')).write_bytes((W/'simulation_validation'/n).read_bytes())
print('R1020 qualification-consistency correction frozen')
