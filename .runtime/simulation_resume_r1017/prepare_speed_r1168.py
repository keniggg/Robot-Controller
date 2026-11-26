import json,sys
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage,run_isolated
C=Path(Path('/tmp/simulation_current_campaign_path').read_text().strip());P=C/'link_r1154/experiments/gpu_render_task_r1156/physics';out=C/'main_motion_prepare_r1168';manifest=C/'source_manifest_r1167.json'
assert json.loads((C/'main_motion_checks_r1167b/results.json').read_bytes())['all_passed']
s,b=_storage(out,'ssd');out.mkdir();cfg=json.loads((P/'configuration_criteria.json').read_bytes())
argv=['-m','simulation_validation.main_motion_speed_diagnostic','--baseline',str(P/'round_00/results.json'),'--queries',str(P/'production_graph/native_moveit/queries.jsonl'),'--query-sequence','4440','--checkpoint-step','55954','--parameter-record',str(C/'simulation_speed_parameters_r1165/derived_parameters.json'),'--native-build',cfg['native_moveit_build']['path'],'--contact-request',str(P/'production_graph/planning_diagnostics/00581_request.bin'),'--contact-response',str(P/'production_graph/planning_diagnostics/00581_response.bin')]
write_new(out/'criteria.json',dict(source_manifest=reference(manifest),plan=reference(C/'simulation_speed_plan_r1164/criteria.json'),argv=argv,physical_steps=0,only_one_native_retime=True,storage_binding=b))
iso=run_isolated(out/'prepared',manifest,argv,cpus=[8,9],timeout_sec=90)
f=out/'prepared/prepared.json';result=dict(prepared=bool(iso['passed'] and f.exists()),isolation=iso,record=reference(f) if f.exists() else None)
write_new(out/'results.json',result);s.validate(out,expected=b);print(json.dumps(result));raise SystemExit(0 if result['prepared'] else 2)
