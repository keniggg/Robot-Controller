import sys,json,time
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import write_new,reference
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');out=C/'time_domains_r1007';s,b=_storage(out,'ssd');out.mkdir()
(out/'TIME_DOMAINS.md').write_bytes((W/'.runtime/simulation_resume_r1000/TIME_DOMAINS.md').read_bytes())
write_new(out/'index.json',dict(at_utc_ns=time.time_ns(),audit=reference(out/'TIME_DOMAINS.md'),source_manifest=reference(C/'source_manifest_r1001.json'),connection_checks=reference(C/'connection_checks_r1001/results.json'),actual_dependency_readiness=reference(C/'gpu_render_task_r1002/actual_worker.json'),task_start=reference(C/'gpu_render_task_r1002/start.json'),prior_cause_still_unconfirmed=True,hardware_connected=False,storage_binding=b))
write_new(C/'checkpoint/PROGRESS_R1007.json',dict(at_utc_ns=time.time_ns(),user_paused=False,status='single-factor connection contrast registered both real workers; physical task running',audit=reference(out/'index.json'),source_manifest=reference(C/'source_manifest_r1001.json'),simulation_phase_success=False,lift_tested=False))
s.validate(out,expected=b);print('time-domain audit and live task binding saved')
