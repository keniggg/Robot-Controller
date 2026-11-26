import json,sys,time,xml.etree.ElementTree as ET
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.freeze import freeze
from simulation_validation.isolation import _storage,run_isolated
from simulation_validation.batch import resources
C=Path(Path('/tmp/simulation_current_campaign_path').read_text().strip());out=C/'main_motion_checks_r1167';s,b=_storage(out,'ssd');out.mkdir()
old=json.loads((C/'source_manifest_r1165.json').read_bytes());m=freeze(C/'source_audit_r612.json')
for item in old.get('additional_executable_bindings',[]):
 assert reference(item['path'])['sha256']==item['sha256'];m['canonical_source_sha256'][item['path']]=item['sha256']
m['additional_executable_bindings']=old.get('additional_executable_bindings',[])
manifest=C/'source_manifest_r1167.json';write_new(manifest,m)
files=['test_main_motion_speed_diagnostic.py','test_worker_finalization.py','test_source_motion_budget.py','test_contact_tolerance_wiring.py']
r=resources();write_new(out/'criteria.json',dict(source_manifest=reference(manifest),files=files,workers=1,cpus=[8,9],resources=r,physical_steps=0,storage_binding=b))
args=['-q','-p','no:cacheprovider','--junitxml='+str(out/'tests/junit.xml'),'--basetemp='+str(out/'tests/data')]+['simulation_validation/'+f for f in files]
argv=['-c',"import sys;sys.path.insert(0,'.runtime/mujoco-3.2.3');import pytest;raise SystemExit(pytest.main("+repr(args)+'))']
began=time.monotonic();iso=run_isolated(out/'tests',manifest,argv,cpus=[8,9],timeout_sec=120)
cases=list(ET.parse(out/'tests/junit.xml').getroot().iter('testcase')) if (out/'tests/junit.xml').exists() else [];bad=[c.attrib for c in cases if any(x.tag in ('failure','error','skipped') for x in c)]
result=dict(all_passed=bool(iso['passed'] and cases and not bad),cases=len(cases),unexpected=bad,isolation=iso,source_manifest=reference(manifest),physical_steps=0,wall_sec=time.monotonic()-began)
write_new(out/'results.json',result);s.validate(out,expected=b);print(json.dumps(result));raise SystemExit(0 if result['all_passed'] else 2)
