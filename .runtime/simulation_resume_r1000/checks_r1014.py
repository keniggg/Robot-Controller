import concurrent.futures,json,sys,xml.etree.ElementTree as ET
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage,run_isolated
from simulation_validation.freeze import freeze
from simulation_validation.batch import resources
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');out=C/'actuation_wiring_checks_r1014';storage,binding=_storage(out,'ssd');out.mkdir()
old=json.loads((C/'source_manifest_r1012.json').read_bytes());new=freeze(C/'source_audit_r612.json');changed=[p for p,h in old['canonical_source_sha256'].items() if reference(p)['sha256']!=h];added=set(new['canonical_source_sha256'])-set(old['canonical_source_sha256'])
assert {Path(p).name for p in changed}=={'a_physics_run.py','a_physics_worker.py','production_sensor_graph.py','virtual_feedback.py','actuation_response_candidate.py'}
assert {Path(p).name for p in added}=={'test_actuation_response_candidate.py'}
manifest=C/'source_manifest_r1014.json';write_new(manifest,new)
groups=[['simulation_validation/test_actuation_response_candidate.py'],['simulation_validation/test_virtual_feedback.py','simulation_validation/test_virtual_execution.py'],['simulation_validation/test_graph_process.py']]
write_new(out/'criteria.json',dict(plan=reference(C/'actuation_wiring_r1013/criteria.json'),changed=changed,added=sorted(added),groups=groups,workers=3,basis='three independent relevant groups; reserve control/display resources',resources=resources(),maximum_physical_tasks=0,storage_binding=binding))
def run(item):
 i,names=item;dest=out/('group_%d'%i);args=['-q','-p','no:cacheprovider','--junitxml='+str(dest/'junit.xml'),'--basetemp='+str(dest/'testdata')]+names
 r=run_isolated(dest,manifest,['-c','import pytest;raise SystemExit(pytest.main('+repr(args)+'))'],cpus=[4+i],timeout_sec=120)
 cases=list(ET.parse(dest/'junit.xml').getroot().iter('testcase')) if (dest/'junit.xml').exists() else []
 return dict(group=names,passed=r['passed'],tests=len(cases),skipped=sum(len(list(x.iter('skipped'))) for x in cases),test_ids=[x.attrib.get('classname','')+'::'+x.attrib['name'] for x in cases],isolation=r)
with concurrent.futures.ThreadPoolExecutor(max_workers=3) as pool:rows=list(pool.map(run,enumerate(groups)))
q=json.loads((C/'contact_requalification_r929/qualification/qualification.json').read_bytes());assert all(reference(p)['sha256']==h for p,h in q['binding']['sources'].items())
ids=[x for r in rows for x in r['test_ids']];assert len(ids)==len(set(ids))
write_new(out/'results.json',dict(all_passed=all(r['passed'] and not r['skipped'] for r in rows),tests=len(ids),exact_test_ids=ids,rows=rows,source_manifest=reference(manifest),historical_cause_confirmed=False,physical_tasks=0))
(out/'helper.py').write_bytes(Path(__file__).read_bytes());storage.validate(out,expected=binding);print([{k:v for k,v in r.items() if k not in ('isolation','test_ids')} for r in rows])
