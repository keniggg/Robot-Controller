"""Run only the 12 affected original checks on actual applied canonical code."""
import argparse
import copy
import json
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET

W=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,checked_path,write_new
from simulation_validation.isolation import _storage,run_isolated
from simulation_validation.batch import resources
from run_support_component_r1588 import audit

C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
D=W/'.runtime/simulation_resume_r1017/staging_resume_r1578/support_integration_r1592'
M=C/'source_manifest_r1592.json';O=C/'support_diagnostic_checks_r1593'
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--expected-preparation-sha256',required=True);args=parser.parse_args()
prep_ref=reference(D/'PREPARATION.json');assert prep_ref['sha256']==args.expected_preparation_sha256
prep=json.loads(checked_path(prep_ref).read_bytes())
control=json.loads((C/'checkpoint/PAUSED.json').read_bytes());assert control['user_paused'] is False
source=json.loads(M.read_bytes());manifest=copy.deepcopy(source)
application=reference(C/'support_diagnostic_plan_r1592/application.json')
assert json.loads(checked_path(application).read_bytes())['source_manifest']==reference(M)
assert all(reference(p)['sha256']==h for p,h in source['canonical_source_sha256'].items())
extras=prep['additional_sources'];ids=prep['expected_case_ids']
assert len(extras)==2 and len(ids)==len(set(ids))==12
for r in extras:
 p=checked_path(r);assert D in p.parents and str(p) not in manifest['canonical_source_sha256']
 manifest['canonical_source_sha256'][str(p)]=r['sha256']
required=extras+prep['candidate_import_refs']
for r in prep['candidate_import_refs']:checked_path(r)
audit_ref=reference(W/'.runtime/simulation_resume_r1017/run_support_component_r1588.py')
assert audit_ref['sha256']=='20bbbecaefab10188c5420cff8087b03a8ea65783dcfc36129598e0741a9e9fc'
res=resources();cpus=list(range(4,12));assert set(cpus)<=set(res['affinity']) and res['cpu_quota_us']=='-1'
assert res['memory']['MemAvailable']>=4*1024**3 and shutil.disk_usage(C).free>=20*1024**3
storage,binding=_storage(O,'ssd');assert binding['filesystem_uuid']=='32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
O.mkdir();write_new(O/'test_source_manifest.json',manifest);test_ref=reference(O/'test_source_manifest.json')
write_new(O/'criteria.json',dict(schema=1,preparation=prep_ref,source_manifest=reference(M),application=application,
 test_manifest=test_ref,expected_case_ids=ids,resources=res,cpus=cpus,maximum_workers=1,
 collect_wall_sec=30,run_wall_sec=60,storage_binding=binding,helper=reference(__file__),
 audit_helper=audit_ref,
 physical_steps=0,hardware_connected=False,automatic_retry=False))
result=dict(schema=1,all_passed=False,source_manifest=reference(M),criteria=reference(O/'criteria.json'),
 collected=0,executed=0,physical_steps=0,hardware_connected=False)
try:
 argv=[str(checked_path(prep['runner']))]
 for phase,options,timeout in [('collect',['--collect-only'],30),('run',[],60)]:
  assert json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused'] is False
  iso=run_isolated(O/phase,O/'test_source_manifest.json',argv+options,cpus=cpus,timeout_sec=timeout)
  result[phase]=audit(O/phase,iso,test_ref,required)
  inv=json.loads((O/phase/'test_inventory.json').read_bytes())
  assert inv['exitstatus']==0 and inv['collected_case_ids']==ids
  proof=json.loads((O/phase/'canonical_import_binding.json').read_bytes())
  assert proof['source_manifest']==reference(M) and proof['staging_module_substitution'] is False
  assert [r['source'] for r in proof['bindings']]==required[-2:]
  result[phase]['canonical_import_binding']=reference(O/phase/'canonical_import_binding.json')
  result['collected' if phase=='collect' else 'executed']=len(inv['collected_case_ids'])
 xml=ET.parse(O/'run/junit.xml');cases=list(xml.iter('testcase'))
 actual=[r.get('classname','')+'::'+r.get('name','') for r in cases]
 expected=json.loads((O/'collect/test_inventory.json').read_bytes())['expected_junit_ids']
 counts={k:len(list(xml.iter(t))) for k,t in [('failures','failure'),('errors','error'),('skipped','skipped')]}
 assert len(cases)==12 and actual==expected and not any(counts.values())
 result.update(all_passed=True,exact_collected_test_coverage=True,actual_junit_ids=actual,
  junit=reference(O/'run/junit.xml'),**counts)
except BaseException as exc:
 result['failure']=type(exc).__name__+': '+str(exc)
 raise
finally:
 result['source_changed']=[p for p,h in source['canonical_source_sha256'].items() if reference(p)['sha256']!=h]
 if result['source_changed']:result['all_passed']=False
 storage.validate(O,expected=binding);write_new(O/'results.json',result)
print(json.dumps(dict(all_passed=result['all_passed'],executed=result['executed'],results=reference(O/'results.json'))))
