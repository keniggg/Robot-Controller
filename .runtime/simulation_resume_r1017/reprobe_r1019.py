import json,sys
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage,run_isolated
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');o=C/'multiaxis_counterexample_r1019';s,b=_storage(o,'ssd');o.mkdir()
code=(W/'.runtime/simulation_resume_r1017/multiaxis_probe.py').read_text();(o/'probe.py').write_text(code)
write_new(o/'criteria.json',dict(resume=reference(C/'resume_r1017/authorization.json'),maximum_constructed_sequences=1,variants=['original','sealed_R1012_candidate'],factor='same 13 constructed writes/feedback events; only isolated header differs',physical_tasks=0,expected='test whether an old B-axis response can clear a new outstanding A-axis probe; no assumption that the old candidate is qualified',storage_binding=b))
r=run_isolated(o/'replay',C/'source_manifest_r1018.json',['-c',code],cpus=[4],timeout_sec=90)
p=o/'replay/results.json';report=json.loads(p.read_bytes()) if p.exists() else None
write_new(o/'results.json',dict(isolation=r,report=reference(p) if p.exists() else None,cases=[dict(variant=x['variant'],terminal=x['terminal']) for x in report['cases']] if report else None,world_success=False))
(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);print('counterexample saved',[(x['variant'],x['terminal']) for x in report['cases']] if report else r['passed'])
