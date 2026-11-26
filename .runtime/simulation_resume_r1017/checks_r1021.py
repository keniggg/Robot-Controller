import concurrent.futures,json,sys,xml.etree.ElementTree as ET
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.freeze import freeze
from simulation_validation.isolation import _storage,run_isolated
from simulation_validation.batch import resources
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');o=C/'candidate_axis_checks_r1021';s,b=_storage(o,'ssd');o.mkdir()
old=json.loads((C/'source_manifest_r1018.json').read_bytes());new=freeze(C/'source_audit_r612.json');changed=[p for p,h in old['canonical_source_sha256'].items() if reference(p)['sha256']!=h];assert {Path(p).name for p in changed}=={'actuation_response_candidate.py','test_actuation_response_candidate.py'};assert set(new['canonical_source_sha256'])==set(old['canonical_source_sha256']);manifest=C/'source_manifest_r1021.json';write_new(manifest,new)
script1=W/'.runtime/simulation_resume_r1017/multiaxis_probe.py';script2=W/'.runtime/simulation_resume_r1017/multiaxis_probe_extra.py'
code1="import sys;sys.argv=['probe','--fixed']\n"+script1.read_text();code2="import sys;sys.argv=['probe','--fixed']\n"+script2.read_text();code3=(C/'actuation_candidate_checks_r1012/child_code.py').read_text()
for name,code in [('counterexample',code1),('extra',code2),('recorded',code3)]: (o/(name+'.py')).write_text(code)
res=resources();assert res['memory']['MemAvailable']>6*1024**3
write_new(o/'criteria.json',dict(plan=reference(C/'candidate_axis_plan_r1020/criteria.json'),changed=changed,source_manifest=reference(manifest),workers=4,basis='four independent frozen-input groups; CPUs4..7, display/control resources reserved',resources=res,physical_tasks=0,fixture_fix=reference(C/'fixture_checks_r1018/results.json'),scripts=[reference(o/(n+'.py')) for n in ['counterexample','extra','recorded']],storage_binding=b))
def run(i):
 dest=o/('group_'+str(i))
 if i<3:argv=['-c',[code1,code2,code3][i]]
 else:
  args=['-q','-p','no:cacheprovider','--junitxml='+str(dest/'junit.xml'),'--basetemp='+str(dest/'testdata'),'simulation_validation/test_actuation_response_candidate.py','simulation_validation/test_virtual_feedback.py','simulation_validation/test_virtual_execution.py'];argv=['-c','import pytest;raise SystemExit(pytest.main('+repr(args)+'))']
 r=run_isolated(dest,manifest,argv,cpus=[4+i],timeout_sec=150)
 report=json.loads((dest/'results.json').read_bytes()) if (dest/'results.json').exists() else None
 if i==0:
  cases={x['variant']:x for x in report['cases']};qualified=(cases['original']['terminal'].startswith('UNCONFIRMED:') and cases['sealed_r1012_candidate']['terminal'].startswith('CONFIRMED:') and cases['current_candidate']['terminal'].startswith('UNCONFIRMED:'))
 elif i==1:qualified=report['current_candidate_expectations_met']
 elif i==2:qualified=report['all_passed'] and len(report['constructed_checks'])==9 and report['cases'][0]['transitions'][-1]['status'].startswith('CONFIRMED:')
 else:
  cases=list(ET.parse(dest/'junit.xml').getroot().iter('testcase'));qualified=len(cases)==19 and not any(list(x.iter('failure')) or list(x.iter('error')) or list(x.iter('skipped')) for x in cases)
 return dict(group=i,passed=bool(r['passed'] and qualified),isolation=r,result=reference(dest/'results.json') if report else reference(dest/'junit.xml'),qualified=qualified)
with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:rows=list(pool.map(run,range(4)))
q=json.loads((C/'contact_requalification_r929/qualification/qualification.json').read_bytes());assert all(reference(p)['sha256']==h for p,h in q['binding']['sources'].items())
write_new(o/'results.json',dict(all_passed=all(r['passed'] for r in rows),rows=rows,source_manifest=reference(manifest),constructed_multiaxis_sequences=3,recorded_replay=1,other_negative_and_boundary_cases=9,wiring_tests=19,prediction_source_files_unchanged=len(q['binding']['sources']),physical_tasks=0,world_success=False))
(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);print('R1021',[(r['group'],r['passed']) for r in rows])
