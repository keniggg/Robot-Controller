import concurrent.futures,json,sys,time,xml.etree.ElementTree as ET
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.freeze import freeze
from simulation_validation.isolation import _storage,run_isolated
from simulation_validation.batch import resources
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
o=C/'contact_baseline_checks_r1066';s,b=_storage(o,'ssd');o.mkdir()
old=json.loads((C/'source_manifest_r1064.json').read_bytes());new=freeze(C/'source_audit_r612.json')
changed={p:h for p,h in new['canonical_source_sha256'].items() if old['canonical_source_sha256'].get(p)!=h}
assert list(changed)==[str(W/'simulation_validation/test_contact_geometry_baseline_candidate.py')],changed
script_path=W/'.runtime/simulation_resume_r1017/replay_contact_baseline_r1062.py'
new['canonical_source_sha256'][str(script_path)]=reference(script_path)['sha256']
new['additional_executable_bindings']=[reference(script_path)]
manifest=C/'source_manifest_r1066.json';write_new(manifest,new)
q=json.loads((C/'contact_requalification_r929/qualification/qualification.json').read_bytes());assert all(reference(p)['sha256']==h for p,h in q['binding']['sources'].items())
script=W/'.runtime/simulation_resume_r1017/replay_contact_baseline_r1062.py';raw=script.read_text();(o/'recorded_replay.py').write_text(raw)
p=C/'link_r1048/experiments/gpu_render_task_r1050/physics'
argv=['replay','--plan',str(C/'contact_baseline_plan_r1060/criteria.json'),'--inputs',str(C/'contact_baseline_inputs_r1061'),'--native-provenance',str(p/'production_graph/native_moveit/provenance.json'),'--output',str(o/'group_0')]
code='import sys;sys.argv='+repr(argv)+'\n'+'exec(compile('+repr(raw)+','+repr(str(script))+',"exec"),dict(__name__="__main__",__file__='+repr(str(script))+'))'
groups=[None,['simulation_validation/test_contact_geometry_baseline_candidate.py'],
 ['simulation_validation/test_contact_baseline_wiring.py','simulation_validation/test_runtime_finalization_wiring.py','simulation_validation/test_virtual_execution.py'],
 ['src/alicia_flexible_grasp_supervisor/tests/test_observation_path_guard.py','src/alicia_flexible_grasp_supervisor/tests/test_contact_linear_compensation.py']]
r=resources();assert r['memory']['MemAvailable']>8*1024**3 and len(r['affinity'])>=12 and float(r['loadavg'].split()[0])<8
write_new(o/'criteria.json',dict(harness_plan=reference(C/'baseline_harness_plan_r1065/criteria.json'),plan=reference(C/'contact_baseline_plan_r1060/criteria.json'),source_manifest=reference(manifest),source_changes=changed,
 original_prediction_qualification_sources_unchanged=len(q['binding']['sources']),groups=groups,
 workers=2,cpus=[[4,5],[6,7]],basis='two affected component groups; reuse unchanged groups2/3; original runtime code unchanged',
 resources=r,replay_script=reference(o/'recorded_replay.py'),inputs=reference(C/'contact_baseline_inputs_r1061/controller_binding.json'),timeout_sec_per_group=180,physical_steps=0,storage_binding=b))
def run(i):
 d=o/('group_'+str(i))
 if i==0:command=code
 else:
  args=['-q','-p','no:cacheprovider','--junitxml='+str(d/'junit.xml'),'--basetemp='+str(d/'testdata')]+groups[i]
  command='import sys;sys.path[:0]='+repr([str(W/'src/alicia_flexible_grasp_supervisor/tests'),str(W/'src/alicia_grasp_modes/tests')])+';import pytest;raise SystemExit(pytest.main('+repr(args)+'))'
 iso=run_isolated(d,manifest,['-c',command],cpus=[4+2*i,5+2*i],timeout_sec=180)
 if i==0:
  result=json.loads((d/'results.json').read_bytes()) if (d/'results.json').exists() else {}
  qualified=bool(result.get('original_planned_point_baseline',{}).get('reason')=='controller desired state is not a stationary hold'
   and result.get('correct_observed_physical_baseline',{}).get('returned') is True
   and result.get('original_velocity_analysis',{}).get('returned') is True
   and result.get('original_strict_velocity',{}).get('returned') is True
   and len(result.get('negative_controls',{}))==4 and all(x.get('returned') is False for x in result.get('negative_controls',{}).values())
   and result.get('physical_steps')==0 and result.get('trajectory_sha256')=='9783e174d05e13b74edd85d78c086737642e6760b6864aafe8a2e5fdb9a279c6')
  n=1;fail=[] if qualified else ['recorded full original geometry/speed or negative expectations not met'];evidence=reference(d/'results.json') if result else None
 else:
  cases=list(ET.parse(d/'junit.xml').getroot().iter('testcase')) if (d/'junit.xml').exists() else []
  fail=[c.attrib for c in cases if any(x.tag in ('failure','error','skipped') for x in c)];n=len(cases);qualified=bool(cases and not fail);evidence=reference(d/'junit.xml') if cases else None
 row=dict(group=i,isolation=iso,collected=n,unexpected=fail,qualified=qualified,passed=bool(iso['passed'] and qualified),evidence=evidence)
 print(json.dumps(dict(group=i,passed=row['passed'],collected=n,unexpected=len(fail))),flush=True);return row
began=time.monotonic()
with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:reruns=list(pool.map(run,[0,1]))
prior=json.loads((C/'contact_baseline_checks_r1064/results.json').read_bytes());assert all(x['passed'] for x in prior['rows'] if x['group'] in [2,3])
rows=reruns+[x for x in prior['rows'] if x['group'] in [2,3]]
result=dict(all_passed=all(x['passed'] for x in rows),rows=rows,pytest_cases=sum(x['collected'] for x in rows if x['group']>0),recorded_replays=1,
 source_manifest=reference(manifest),wall_sec=time.monotonic()-began,resource_after=resources(),original_prediction_qualification_sources_unchanged=len(q['binding']['sources']),physical_steps=0,simulation_phase_success=False,lift_tested=False)
write_new(o/'results.json',result);(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);print(json.dumps(dict(all_passed=result['all_passed'],pytest_cases=result['pytest_cases'],wall_sec=result['wall_sec'])),flush=True)
raise SystemExit(0 if result['all_passed'] else 2)
