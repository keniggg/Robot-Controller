import sys,time
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import write_new,reference
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');out=C/'actuation_candidate_plan_r1011';s,b=_storage(out,'ssd');out.mkdir()
write_new(out/'criteria.json',dict(at_utc_ns=time.time_ns(),trace=reference(C/'actuation_trace_r1010/replay/results.json'),runtime=reference(C/'runtime_review_r1008/results.json'),finding='exact recorded original guard replay has zero status mismatches; changing final hold classification does not remove failure; final re-probe eligible only Joint3 despite earlier confirmed motion and fresh feedback',factor='only for already CONFIRMED state, arm a new cumulative-command response probe when an axis still has same-direction demand at least the existing command_probe_min_delta; initial acquisition, active probe, limits and timeouts unchanged',reason='small or opposite remaining demand cannot guarantee the extra measured displacement required by a newly armed probe near a settled endpoint',maximum_recorded_replays=1,maximum_constructed_negative_and_boundary_cases=10,maximum_physical_tasks=0,production_files_writable=False,qualification='candidate only; no runtime selection or deployment yet',storage_binding=b))
print('R1011 finite isolated source candidate plan saved')
