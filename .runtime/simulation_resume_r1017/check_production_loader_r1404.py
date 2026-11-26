"""Finite loader/default-consumer checks plus one real-record import probe."""
import concurrent.futures
import copy
import json
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage,run_isolated

C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
B=W/'.runtime/simulation_resume_r1017'
out=C/'production_loader_checks_r1404'
manifest=C/'source_manifest_r1403.json'
active=json.loads(manifest.read_bytes())
for p,h in active['canonical_source_sha256'].items():assert reference(p)['sha256']==h,p
assert not out.exists() and not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
files=['test_production_candidate_loader.py','test_a_twin_evaluator.py','test_graph_process.py',
       'test_twin_boundary.py','test_closure_phase.py','test_qualification_scan_cache.py',
       'test_simulation_parameter_record.py','test_graph_ipc_wall_budget.py','test_direct_graph_pipe.py']
storage,binding=_storage(out,'ssd');out.mkdir()
default=copy.deepcopy(active);record=default.pop('production_candidate_record')
write_new(out/'defaultoff_source_manifest.json',default)
default_path=out/'defaultoff_source_manifest.json'
write_new(out/'criteria.json',dict(schema=1,source_manifest=reference(manifest),
    defaultoff_manifest=reference(default_path),production_candidate_record=record,
    plan=reference(C/'production_loader_plan_r1386/criteria.json'),
    correction_plan=reference(C/'production_loader_test_correction_r1398/criteria.json'),
    probe_correction_plan=reference(C/'production_loader_probe_correction_r1401/criteria.json'),
    worker_fixture_correction_plan=reference(C/'worker_prefix_test_correction_r1403/criteria.json'),
    files=[reference(W/'simulation_validation'/f) for f in files],
    expected_new_loader_cases=64,collect_before_execution=True,maximum_parallel_workers=8,
    test_cpu_sets=list(range(4,12)),outer_wall_budget_per_file_sec=120.,
    old_441_reexecuted=False,automatic_retry=False,physical_steps=0,hardware_connected=False,
    real_probe_scope='ordinary actual-candidate module imports and transparent helper observer with constructed app/provider inputs',
    storage_binding=binding,helper=reference(__file__)))
started=time.monotonic()

def junit_key(nodeid):
    parts=nodeid.split('::')
    return parts[0][:-3].replace('/','.')+(''.join('.'+p for p in parts[1:-1]))+'::'+parts[-1]

def group(index,stage):
    name=files[index];p=out/(stage+'_%02d'%index)
    argv=[str(B/'run_production_loader_tests_r1388.py'),'--test-file',name]
    if stage=='collect':argv+=['--collect-only']
    r=dict(test_file=name,source_manifest=reference(default_path),output=str(p),passed=False)
    try:
        iso=run_isolated(p,default_path,argv,cpus=[4+(index%8)],timeout_sec=120.)
        r['isolation']=reference(p/'isolation_result.json');r['isolation_summary']=iso
        inventory=p/'test_inventory.json'
        data=json.loads(inventory.read_bytes()) if inventory.exists() else {}
        ids=data.get('collected_case_ids',[])
        r.update(collected_nodeids=reference(inventory) if inventory.exists() else None,
                 nodeids=ids,cases=len(ids),case_ids=[junit_key(x) for x in ids])
        passed=bool(iso['passed'] and data.get('exitstatus')==0 and ids and len(ids)==len(set(ids)))
        if stage=='run':
            xml=p/'junit.xml';root=ET.parse(xml).getroot()
            suites=[root] if root.tag=='testsuite' else list(root.iter('testsuite'))
            count={k:sum(int(s.get(k,0)) for s in suites) for k in ('tests','failures','errors','skipped')}
            actual=[t.get('classname','')+'::'+t.get('name','') for t in root.iter('testcase')]
            r.update(junit=reference(xml),junit_counts=count,actual_junit_ids=actual)
            passed=bool(passed and count==dict(tests=len(ids),failures=0,errors=0,skipped=0)
                        and sorted(actual)==sorted(r['case_ids']))
        r['passed']=passed
    except BaseException as exc:r['error']=dict(type=type(exc).__name__,message=str(exc))
    return r

with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:
    collected=list(pool.map(lambda i:group(i,'collect'),range(len(files))))
all_ids=[x for r in collected for x in r.get('nodeids',[])]
collection_complete=all(r['passed'] for r in collected) and len(all_ids)==len(set(all_ids))
write_new(out/'collected_cases.json',dict(groups=collected,total_cases=len(all_ids),
    exact_distinct=len(all_ids)==len(set(all_ids)),collection_complete=collection_complete))
executed=[];probe=dict(passed=False,source_manifest=reference(manifest))
if collection_complete and collected[0]['cases']==64:
    first=group(0,'run');executed.append(first)
    if first['passed']:
        p=out/'real_import_probe'
        try:
            iso=run_isolated(p,manifest,[str(B/'production_loader_real_probe_r1388.py')],cpus=[4],timeout_sec=120.)
            f=p/'results.json';data=json.loads(f.read_bytes()) if f.exists() else {}
            probe.update(result=reference(f) if f.exists() else None,
                         isolation=reference(p/'isolation_result.json'),isolation_summary=iso,
                         passed=bool(iso['passed'] and data.get('passed') is True))
        except BaseException as exc:probe['error']=dict(type=type(exc).__name__,message=str(exc))
        if probe['passed']:
            with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:
                executed+=list(pool.map(lambda i:group(i,'run'),range(1,len(files))))
coverage=bool(len(executed)==len(files) and all(a.get('nodeids')==b.get('nodeids') for a,b in zip(collected,executed)))
groups=[]
for a,b in zip(collected,executed):
    expected_file=out/('expected_junit_%02d.json'%len(groups))
    expected_ref=write_new(expected_file,dict(kind='expected_junit_ids_derived_from_actual_collected_nodeids',
         nodeids=a['nodeids'],case_ids=a['case_ids']))
    groups.append(dict(b,collected_nodeids=a['collected_nodeids'],collected_junit_ids=expected_ref,
        run_inventory=b.get('collected_nodeids'),exact_group_coverage=a.get('nodeids')==b.get('nodeids')))
all_passed=bool(collection_complete and coverage and probe['passed'] and all(r['passed'] for r in executed))
result=dict(schema=1,all_passed=all_passed,source_manifest=reference(manifest),
    plan=reference(C/'production_loader_plan_r1386/criteria.json'),
    correction_plan=reference(C/'production_loader_test_correction_r1398/criteria.json'),
    probe_correction_plan=reference(C/'production_loader_probe_correction_r1401/criteria.json'),
    worker_fixture_correction_plan=reference(C/'worker_prefix_test_correction_r1403/criteria.json'),production_candidate_record=record,
    criteria=reference(out/'criteria.json'),collected=reference(out/'collected_cases.json'),
    groups=groups,real_import_probe=probe,collection_complete=collection_complete,
    expected_total_cases=len(all_ids),total_cases=sum(r.get('cases',0) for r in executed),
    exact_collected_test_coverage=coverage,wall_sec=time.monotonic()-started,
    physical_steps_started_by_checks=0,complete_task_passed=False,hardware_connected=False)
write_new(out/'results.json',result);storage.validate(out,expected=binding)
print(json.dumps(dict(output=str(out),all_passed=all_passed,collection_complete=collection_complete,
    expected_total_cases=len(all_ids),total_cases=result['total_cases'],real_probe_passed=probe['passed'],
    group_failures=[r['test_file'] for r in executed if not r['passed']]),ensure_ascii=False))
if not all_passed:raise SystemExit(2)
