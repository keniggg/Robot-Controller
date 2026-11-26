import sys,json,xml.etree.ElementTree as ET
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.freeze import freeze
from simulation_validation.isolation import _storage,run_isolated
C=Path(Path('/tmp/simulation_current_campaign_path').read_text().strip());o=C/'gripper_clock_baseline_r1248b';old=json.loads((C/'source_manifest_r1231.json').read_bytes());new=freeze(C/'source_audit_r612.json')
for ref in old.get('additional_executable_bindings',[]):
 assert reference(ref['path'])==ref;new['canonical_source_sha256'][ref['path']]=ref['sha256']
new['additional_executable_bindings']=old.get('additional_executable_bindings',[])
assert set(new['canonical_source_sha256'])-set(old['canonical_source_sha256'])=={str(W/'simulation_validation/test_gated_gripper_handoff.py')}
assert {p for p,h in old['canonical_source_sha256'].items() if new['canonical_source_sha256'].get(p)!=h}=={str(W/'simulation_validation/virtual_execution.py')}
s,b=_storage(o,'ssd');o.mkdir();manifest=C/'source_manifest_r1248_baseline_b.json';write_new(manifest,new)
node='simulation_validation/test_gated_gripper_handoff.py::test_mock_completed_coordinate_allows_changed_finger_command_but_retains_arm'
write_new(o/'criteria.json',dict(plan=reference(C/'gripper_clock_plan_r1247/criteria.json'),axis_addendum=reference(C/'gripper_clock_plan_r1247/axis_handoff/criteria.json'),source_manifest=reference(manifest),nodeid=node,expected_failure='gated coordinate actual held command changed',expected_cases=1,physical_steps=0,storage_binding=b))
d=o/'native';args=['-q','-p','no:cacheprovider','--junitxml='+str(d/'junit.xml'),'--basetemp='+str(d/'testdata'),node]
code="import os,sys;os.environ['MUJOCO_GL']='disable';sys.path.insert(0,'.runtime/mujoco-3.2.3');sys.path.insert(0,'src/alicia_flexible_grasp_supervisor/tests');import pytest;raise SystemExit(pytest.main("+repr(args)+"))"
iso=run_isolated(d,manifest,['-c',code],cpus=[4],timeout_sec=180)
cases=list(ET.parse(d/'junit.xml').getroot().iter('testcase'));failures=[x for c in cases for x in c if x.tag=='failure'];expected=(len(cases)==1 and len(failures)==1 and 'gated coordinate actual held command changed' in (failures[0].text or '') and iso['returncode']==1 and not iso.get('source_changed'))
write_new(o/'results.json',dict(expected_adjacent_failure_reproduced=expected,test_passed=False,isolation=iso,source_manifest=reference(manifest),junit=reference(d/'junit.xml'),physical_steps=0,full_task_success=False))
s.validate(o,expected=b);print(json.dumps(dict(expected_adjacent_failure_reproduced=expected)));raise SystemExit(0 if expected else 2)
