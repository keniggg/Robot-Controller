import json,sys,xml.etree.ElementTree as E
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage,run_isolated
C=Path(Path('/tmp/simulation_current_campaign_path').read_text().strip());out=C/'main_motion_checks_r1167b';manifest=C/'source_manifest_r1167.json';s,b=_storage(out,'ssd');out.mkdir()
old=C/'main_motion_checks_r1167/tests/junit.xml'
args=['-q','-p','no:cacheprovider','--junitxml='+str(out/'tests/junit.xml'),'--basetemp='+str(out/'tests/data'),'simulation_validation/test_main_motion_speed_diagnostic.py']
write_new(out/'criteria.json',dict(original=reference(old),source_manifest=reference(manifest),repair='test-only MUJOCO_GL=disable; runtime code unchanged',runtime_source_unchanged=True,storage_binding=b))
iso=run_isolated(out/'tests',manifest,['-c',"import os,sys;os.environ['MUJOCO_GL']='disable';sys.path.insert(0,'.runtime/mujoco-3.2.3');import pytest;raise SystemExit(pytest.main("+repr(args)+'))'],cpus=[8,9],timeout_sec=60)
rows=list(E.parse(out/'tests/junit.xml').getroot().iter('testcase'));oldrows=list(E.parse(old).getroot().iter('testcase'));others=[x for x in oldrows if x.get('classname')!='simulation_validation.test_main_motion_speed_diagnostic'];combined=others+rows
ids=[(x.get('classname'),x.get('name')) for x in combined];oldids=[(x.get('classname'),x.get('name')) for x in oldrows];assert set(ids)==set(oldids) and len(ids)==len(set(ids))
bad=[x.attrib for x in combined if any(z.tag in ('error','failure','skipped') for z in x)]
result=dict(all_passed=bool(iso['passed'] and not bad),cases=len(ids),rerun_cases=len(rows),reused_cases=len(others),isolation=iso,source_manifest=reference(manifest),exact_case_set=True,unexpected=bad,physical_steps=0)
write_new(out/'results.json',result);s.validate(out,expected=b);print(json.dumps(result));raise SystemExit(0 if result['all_passed'] else 2)
