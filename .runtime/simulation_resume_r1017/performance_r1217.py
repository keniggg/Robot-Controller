import json,sys,importlib.util
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W));B=W/'.runtime/simulation_resume_r1017'
from simulation_validation.evidence import reference,checked_path,write_new
from simulation_validation.isolation import _storage
C=Path(Path('/tmp/simulation_current_campaign_path').read_text().strip());P=C/'link_r1211/experiments/gpu_render_task_r1213/physics';out=C/'performance_r1217'
s,b=_storage(out,'ssd');out.mkdir()
helper=B/'performance_r1204.py';assert reference(helper)['sha256']=='ed37534ea9f76b646dfe1539e620c47e41269408e75368f05681be60855ecc6c'
spec=importlib.util.spec_from_file_location('sealed_performance',helper);mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
run=mod.analyze_run('R1213',P,mod.sealed_inputs(P));prior=reference(C/'performance_r1204/results.json');old=json.loads(checked_path(prior).read_bytes())
comparisons={}
for label in ('R1156','R1201'):
 a=old['runs'][label]['main_motion'];z=run['main_motion'];comparisons[label]=dict(actual_main_wall_speedup=a['wall_sec']/z['wall_sec'],old_wall_sec=a['wall_sec'],current_wall_sec=z['wall_sec'],same_interval_definition=True,isolated_single_cause_claimed=False)
write_new(out/'results.json',dict(schema=1,run=run,prior_analysis=prior,comparisons=comparisons,helper=reference(__file__),analysis_helper=reference(helper),hardware_connected=False,full_task_success=False,realtime_acceptance=False,storage_binding=b))
s.validate(out,expected=b);print(json.dumps(dict(main_motion=run['main_motion'],comparisons=comparisons)))
