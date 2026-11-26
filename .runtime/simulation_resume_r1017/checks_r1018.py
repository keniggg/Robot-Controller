import json,sys,xml.etree.ElementTree as ET
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage,run_isolated
from simulation_validation.freeze import freeze
from simulation_validation.batch import resources
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');o=C/'fixture_checks_r1018';s,b=_storage(o,'ssd');o.mkdir()
old=json.loads((C/'source_manifest_r1014.json').read_bytes());new=freeze(C/'source_audit_r612.json');changed=[p for p,h in old['canonical_source_sha256'].items() if reference(p)['sha256']!=h];assert {Path(p).name for p in changed}=={'test_virtual_feedback.py'};assert set(new['canonical_source_sha256'])==set(old['canonical_source_sha256'])
manifest=C/'source_manifest_r1018.json';write_new(manifest,new)
write_new(o/'criteria.json',dict(resume=reference(C/'resume_r1017/authorization.json'),prior_failure=reference(C/'actuation_wiring_checks_r1014/results.json'),changed=changed,scope='test-only curve_start initialization matching real constructor; all assertions and runtime sources unchanged',workers=1,worker_basis='one previously failing relevant group only; do not rerun unchanged passed groups',resources=resources(),maximum_physical_tasks=0,storage_binding=b))
d=o/'group';args=['-q','-p','no:cacheprovider','--junitxml='+str(d/'junit.xml'),'--basetemp='+str(d/'testdata'),'simulation_validation/test_virtual_feedback.py','simulation_validation/test_virtual_execution.py'];r=run_isolated(d,manifest,['-c','import pytest;raise SystemExit(pytest.main('+repr(args)+'))'],cpus=[4],timeout_sec=120)
cases=list(ET.parse(d/'junit.xml').getroot().iter('testcase'));assert len(cases)==10
prior=json.loads((C/'actuation_wiring_checks_r1014/results.json').read_bytes());reused=[x for x in prior['rows'] if x['passed']];assert sum(x['tests'] for x in reused)==17
write_new(o/'results.json',dict(all_passed=r['passed'] and len(cases)==10,rerun_tests=len(cases),reused_previously_passed_tests=17,combined_tests=27,isolation=r,source_manifest=reference(manifest),previous_result=reference(C/'actuation_wiring_checks_r1014/results.json'),physical_tasks=0))
(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);print('R1018 fixture group:',r['passed'],'10 rerun; 17 unchanged passes retained')
