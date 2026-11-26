"""Collected, finite storage policy and original packet-consumer checks."""
import concurrent.futures,copy,json,sys,time,xml.etree.ElementTree as ET
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage,run_isolated
from simulation_validation.batch import resources
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
B=W/'.runtime/simulation_resume_r1017';out=C/'sensor_codec_checks_r1445';manifest=C/'source_manifest_r1444.json'
assert not out.exists();control=json.loads((C/'checkpoint/PAUSED.json').read_bytes())
assert not control['user_paused'] and control['resume']==reference(C/'resume_r1422/authorization.json')
m=json.loads(manifest.read_bytes());assert all(reference(p)['sha256']==h for p,h in m['canonical_source_sha256'].items())
record=m['sensor_stream_codec_record'];files=['test_sensor_stream_codec_policy.py','test_sensor_stream_storage_policy.py','test_sensor_stream.py',
    'test_live_telemetry.py','test_unknown_packet.py','test_depth_record.py','test_sensor_fault.py','test_sensor_process.py']
res=resources();assert res['memory']['MemAvailable']>6*1024**3 and set(range(4,12))<=set(res['affinity'])
storage,binding=_storage(out,'ssd');out.mkdir();default=copy.deepcopy(m);default.pop('sensor_stream_codec_record')
write_new(out/'defaultoff_source_manifest.json',default);off=out/'defaultoff_source_manifest.json'
write_new(out/'criteria.json',dict(schema=1,source_manifest=reference(manifest),defaultoff_manifest=reference(off),
    plan=reference(C/'sensor_codec_plan_r1443/criteria.json'),stream_codec_record=record,
    files=[reference(W/'simulation_validation'/n) for n in files],runner=reference(B/'run_sensor_codec_tests_r1445.py'),
    collect_before_execution=True,maximum_parallel_workers=8,actual_file_workers=8,cpus=list(range(4,12)),
    wall_budget_per_entry_sec=120.,resources=res,retained_loader_checks=reference(C/'production_loader_checks_r1404/results.json'),
    retained_loader_checks_reexecuted=False,retained_qualification_reexecuted=False,
    storage_binding=binding,physics_steps=0,hardware_connected=False,helper=reference(__file__)))
began=time.monotonic()
def key(node):
    parts=node.split('::');return parts[0][:-3].replace('/','.')+''.join('.'+x for x in parts[1:-1])+'::'+parts[-1]
def group(index,stage):
    name=files[index];p=out/f'{stage}_{index:02d}';argv=[str(B/'run_sensor_codec_tests_r1445.py'),'--test-file',name]
    if stage=='collect':argv+=['--collect-only']
    row=dict(test_file=name,output=str(p),source_manifest=reference(off),passed=False)
    try:
        iso=run_isolated(p,off,argv,cpus=[4+index],timeout_sec=120.)
        inv=json.loads((p/'test_inventory.json').read_bytes());ids=inv['collected_case_ids']
        row.update(isolation=reference(p/'isolation_result.json'),isolation_summary=iso,
            inventory=reference(p/'test_inventory.json'),nodeids=ids,case_ids=[key(n) for n in ids],cases=len(ids))
        ok=bool(iso['passed'] and inv['exitstatus']==0 and ids and len(ids)==len(set(ids)))
        if stage=='run':
            tree=ET.parse(p/'junit.xml');ts=list(tree.iter('testsuite'))
            counts={k:sum(int(s.get(k,0)) for s in ts) for k in ['tests','failures','errors','skipped']}
            actual=[x.get('classname','')+'::'+x.get('name','') for x in tree.iter('testcase')]
            row.update(junit=reference(p/'junit.xml'),junit_counts=counts,actual_junit_ids=actual)
            ok=ok and counts==dict(tests=len(ids),failures=0,errors=0,skipped=0) and sorted(actual)==sorted(row['case_ids'])
        row['passed']=bool(ok)
    except BaseException as e:row['error']=dict(type=type(e).__name__,message=str(e))
    return row
with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:col=list(pool.map(lambda i:group(i,'collect'),range(len(files))))
ids=[n for x in col for n in x.get('nodeids',[])];complete=all(x['passed'] for x in col) and len(ids)==len(set(ids))
write_new(out/'collected_cases.json',dict(groups=col,total_cases=len(ids),collection_complete=complete))
runs=[]
if complete:
    with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:runs=list(pool.map(lambda i:group(i,'run'),range(len(files))))
coverage=bool(len(runs)==len(col) and all(a.get('nodeids')==b.get('nodeids') for a,b in zip(col,runs)))
groups=[dict(b,collected_inventory=a.get('inventory'),exact_group_coverage=a.get('nodeids')==b.get('nodeids')) for a,b in zip(col,runs)]
passed=bool(complete and coverage and all(x['passed'] for x in runs))
write_new(out/'results.json',dict(schema=1,all_passed=passed,source_manifest=reference(manifest),
    plan=reference(C/'sensor_codec_plan_r1443/criteria.json'),stream_codec_record=record,
    criteria=reference(out/'criteria.json'),collected=reference(out/'collected_cases.json'),groups=groups,
    collection_complete=complete,exact_collected_test_coverage=coverage,expected_total_cases=len(ids),
    total_cases=sum(x.get('cases',0) for x in runs),wall_sec=time.monotonic()-began,
    physical_steps=0,hardware_connected=False,full_task_passed=False))
storage.validate(out,expected=binding)
print(json.dumps(dict(all_passed=passed,total_cases=sum(x.get('cases',0) for x in runs),expected_total_cases=len(ids),
    failed_files=[x['test_file'] for x in runs if not x['passed']],output=str(out)),ensure_ascii=False))
if not passed:raise SystemExit(2)
