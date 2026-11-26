import json,sys,time
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage,run_isolated
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
o=C/'conditional_shifted_checks_r1079';s,b=_storage(o,'ssd');o.mkdir()
manifest=json.loads((C/'source_manifest_r1066.json').read_bytes())
for p,h in manifest['canonical_source_sha256'].items():assert reference(p)['sha256']==h,p
script=W/'.runtime/conditional_shifted_r1078.py';raw=script.read_text();manifest['canonical_source_sha256'][str(script)]=reference(script)['sha256'];manifest.setdefault('additional_executable_bindings',[]).append(reference(script))
path=C/'source_manifest_r1079.json';write_new(path,manifest)
d=o/'component';argv=['conditional','--plan',str(C/'conditional_shifted_plan_r1077/criteria.json'),'--output',str(d)]
write_new(o/'criteria.json',dict(plan=reference(C/'conditional_shifted_plan_r1077/criteria.json'),source_manifest=reference(path),script=reference(script),physical_steps=0,network_requests=0,cpus=[4,5],timeout_sec=180,storage_binding=b))
code='import sys;sys.argv='+repr(argv)+'\nexec(compile('+repr(raw)+','+repr(str(script))+',"exec"),dict(__name__="__main__",__file__='+repr(str(script))+'))'
iso=run_isolated(d,path,['-c',code],cpus=[4,5],timeout_sec=180)
result=json.loads((d/'results.json').read_bytes()) if (d/'results.json').exists() else None
qualified=bool(result and result.get('all_replayed_checks_passed') is True and result.get('actual_native_queries')==2 and result.get('native_queries_attempted')==2)
write_new(o/'results.json',dict(component_passed=bool(iso['passed'] and qualified),isolation=iso,component_result=reference(d/'results.json') if result else None,source_manifest=reference(path),physical_steps=0,simulation_phase_success=False))
(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);print(json.dumps(dict(component_passed=bool(iso['passed'] and qualified),result=str(d/'results.json'))))
