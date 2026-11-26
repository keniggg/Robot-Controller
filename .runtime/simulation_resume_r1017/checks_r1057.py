import json,sys,time,xml.etree.ElementTree as ET
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.freeze import freeze
from simulation_validation.isolation import _storage,run_isolated
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
o=C/'handoff_finalize_checks_r1057';s,b=_storage(o,'ssd');o.mkdir()
old=json.loads((C/'source_manifest_r1044.json').read_bytes());new=freeze(C/'source_audit_r612.json')
changes=[p for p,h in old['canonical_source_sha256'].items() if new['canonical_source_sha256'].get(p)!=h]
assert changes==[str(W/'simulation_validation/test_reference_write_barrier.py')],changes
assert set(new['canonical_source_sha256'])==set(old['canonical_source_sha256'])
manifest=C/'source_manifest_r1057.json';write_new(manifest,new)
prior=json.loads((C/'handoff_finalize_checks_r1055/results.json').read_bytes());assert [r['group'] for r in prior['rows'] if not r['passed']]==[0]
write_new(o/'criteria.json',dict(plan=reference(C/'mock_snapshot_plan_r1056/criteria.json'),source_manifest=reference(manifest),
 runtime_source_unchanged=True,only_test_file_changed=changes,previous=reference(C/'handoff_finalize_checks_r1055/results.json'),rerun_groups=[0],reused_passed_groups=[1,2,3,4,5,6,7],workers=1,basis='only one affected frozen-input test group; no reason to rerun seven unchanged passed groups',storage_binding=b))
d=o/'group_0';args=['-q','-p','no:cacheprovider','--junitxml='+str(d/'junit.xml'),'--basetemp='+str(d/'testdata'),'simulation_validation/test_reference_write_barrier.py']
code='import sys;sys.path[:0]='+repr([str(W/'src/alicia_flexible_grasp_supervisor/tests'),str(W/'src/alicia_grasp_modes/tests')])+';import pytest;raise SystemExit(pytest.main('+repr(args)+'))'
began=time.monotonic();iso=run_isolated(d,manifest,['-c',code],cpus=[4],timeout_sec=180)
cases=list(ET.parse(d/'junit.xml').getroot().iter('testcase')) if (d/'junit.xml').exists() else [];bad=[c.attrib for c in cases if any(x.tag in ('failure','error','skipped') for x in c)]
row=dict(group=0,files=['test_reference_write_barrier.py'],isolation=iso,collected=len(cases),unexpected=bad,passed=bool(iso['passed'] and cases and not bad),junit=reference(d/'junit.xml') if cases else None)
rows=[row]+[r for r in prior['rows'] if r['passed']];assert [r['group'] for r in rows]==list(range(8))
q=json.loads((C/'contact_requalification_r929/qualification/qualification.json').read_bytes());assert all(reference(p)['sha256']==h for p,h in q['binding']['sources'].items())
result=dict(all_passed=all(r['passed'] for r in rows),rows=rows,total_cases=sum(r['collected'] for r in rows),source_manifest=reference(manifest),
 runtime_source_unchanged=True,exact_file_set_no_duplicates=True,reused_passes=reference(C/'handoff_finalize_checks_r1055/results.json'),
 original_prediction_qualification_sources_unchanged=len(q['binding']['sources']),wall_sec=time.monotonic()-began,physical_task_entries=0,simulation_phase_success=False,lift_tested=False)
write_new(o/'results.json',result);(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b)
print(json.dumps(dict(all_passed=result['all_passed'],total_cases=result['total_cases'],rerun_passed=row['passed'],unexpected=len(bad),wall_sec=result['wall_sec'])),flush=True)
raise SystemExit(0 if result['all_passed'] else 2)
