"""One finite isolated diagnostic component, after the owned physics is sealed."""
import argparse
import copy
import json
from pathlib import Path
import shutil
import sys
import time
import xml.etree.ElementTree as ET

W=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,checked_path,write_new
from simulation_validation.isolation import _storage,run_isolated
from simulation_validation.batch import resources

C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
D=W/'.runtime/simulation_resume_r1017/staging_resume_r1578/support_cost_analysis'
M=C/'source_manifest_r1562.json'
O=C/'support_diagnostic_component_r1588'
CPUS=list(range(4,12))

def need(ok,why):
    if not ok:raise ValueError(why)

def read(ref):return json.loads(checked_path(ref).read_bytes())

def audit(root,iso,manifest_ref,required):
    need(iso['passed'] is True and iso['returncode']==0 and not iso['source_changed']
         and not iso['import_violations'] and not iso['boundary_attempts']
         and iso['source_manifest_sha256']==manifest_ref['sha256'],'isolated execution failed')
    cmd=read(reference(root/'command.json'))
    need(cmd['manifest']==manifest_ref['path'] and cmd['cpus']==CPUS
         and cmd['network_permitted'] is False and cmd['hardware_access'] is False
         and cmd['production_writable'] is False,'isolation command differs')
    files=sorted(root.glob('imports.*.json'));need(len(files)==iso['imported_source_audits']>0,'missing import audits')
    frozen=read(manifest_ref)['canonical_source_sha256'];actual={}
    bootstrap=read(reference(root/'bootstrap_manifest.json'))
    for f in files:
        report=read(reference(f));need(report['complete'] and not report['violations'],'incomplete source audit')
        for row in report['sources']:
            category=row['category'];p=row['path'];h=row['sha256']
            need(category in ('project','runner_bootstrap') and row['expected_sha256']==h
                 and reference(p)['sha256']==h,'unbound or changed executed source')
            need((frozen if category=='project' else bootstrap).get(p)==h,'source absent from execution manifest')
            actual[p]=h
    need(all(actual.get(r['path'])==r['sha256'] for r in required),'candidate, test or runner not actually imported')
    return dict(isolation=reference(root/'isolation_result.json'),command=reference(root/'command.json'),
                imports=[reference(f) for f in files])

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--expected-preparation-sha256',required=True)
    args=parser.parse_args()
    control=read(reference(C/'checkpoint/PAUSED.json'));need(control['user_paused'] is False,'user paused')
    closed_ref=reference(C/'runtime_review_r1584/results.json');closed=read(closed_ref)
    need(closed['cleanup_complete'] is True and closed.get('review_error') is None,'owned physics not sealed')
    need(closed['source_manifest']==reference(M),'closed source differs')
    prep_ref=reference(D/'PREPARATION.json');need(prep_ref['sha256']==args.expected_preparation_sha256,'preparation differs')
    prep=read(prep_ref);need(prep['source_manifest']==reference(M),'base source differs')
    sources=prep['additional_sources'];ids=prep['expected_case_ids'];fixtures=prep['historical_reports']
    need(len(sources)==4 and len(ids)==len(set(ids))==26 and len(fixtures)==2,'finite inventory differs')
    source=read(reference(M));manifest=copy.deepcopy(source)
    for p,h in source['canonical_source_sha256'].items():need(reference(p)['sha256']==h,'active source changed')
    for r in sources:
        path=checked_path(r);need(D in path.parents and r['path'] not in manifest['canonical_source_sha256'],'staging source scope differs')
        manifest['canonical_source_sha256'][r['path']]=r['sha256']
    for r in fixtures:checked_path(r)
    storage,binding=_storage(O,'ssd');res=resources()
    need(binding['filesystem_uuid']=='32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
         and shutil.disk_usage(C).free>=20*1024**3,'SSD identity or reserve differs')
    need(set(CPUS)<=set(res['affinity']) and res['cpu_quota_us']=='-1'
         and res['memory']['MemAvailable']>=6*1024**3,'component resource budget unavailable')
    O.mkdir();write_new(O/'test_source_manifest.json',manifest);test_ref=reference(O/'test_source_manifest.json')
    write_new(O/'criteria.json',dict(schema=1,source_manifest=reference(M),test_manifest=test_ref,
        preparation=prep_ref,closed_prior_task=closed_ref,continuation=control['continuation'],
        expected_case_ids=ids,resources=res,cpus=CPUS,maximum_workers=1,collect_wall_sec=30,
        run_wall_sec=240,storage_binding=binding,helper=reference(__file__),
        derived_fixture=True,algorithm_reexecuted=False,physical_steps=0,automatic_retry=False))
    result=dict(schema=1,all_passed=False,criteria=reference(O/'criteria.json'),source_manifest=reference(M),
        collected=0,executed=0,physical_steps=0,hardware_connected=False,automatic_adoption=False)
    start=time.monotonic()
    try:
        argv=[str(checked_path(prep['runner']))]
        col=run_isolated(O/'collect',O/'test_source_manifest.json',argv+['--collect-only'],cpus=CPUS,timeout_sec=30)
        result['collection']=audit(O/'collect',col,test_ref,sources+[prep['baseline_diagnostic_source']])
        inventory=read(reference(O/'collect/test_inventory.json'))
        need(inventory['exitstatus']==0 and inventory['collected_case_ids']==ids,'actual collection differs')
        result['collected']=len(ids)
        need(read(reference(C/'checkpoint/PAUSED.json'))['user_paused'] is False,'user paused before execution')
        run=run_isolated(O/'run',O/'test_source_manifest.json',argv,cpus=CPUS,timeout_sec=240)
        result['execution']=audit(O/'run',run,test_ref,sources+[prep['baseline_diagnostic_source']])
        inv=read(reference(O/'run/test_inventory.json'));xml=ET.parse(O/'run/junit.xml')
        cases=list(xml.iter('testcase'));actual=[r.get('classname','')+'::'+r.get('name','') for r in cases]
        counts={k:len(list(xml.iter(tag))) for k,tag in [('failures','failure'),('errors','error'),('skipped','skipped')]}
        result.update(executed=len(cases),actual_junit_ids=actual,junit=reference(O/'run/junit.xml'),**counts)
        need(inv['exitstatus']==0 and inv['collected_case_ids']==ids and len(cases)==26
             and actual==inventory['expected_junit_ids'] and not any(counts.values()),'execution coverage or verdict failed')
        tmp=O/'run/pytest_tmp'
        comparisons=sorted(sub/'comparison.json' for sub in tmp.iterdir()
            if sub.is_dir() and not sub.is_symlink() and (sub/'comparison.json').is_file())
        need(len(comparisons)==2,'paired measurement missing')
        pairs=[]
        for path in comparisons:
            row=read(reference(path));need(row['derived_fixture'] and not row['support_algorithm_reexecuted'],'fixture attribution differs')
            sizes={label:sum(f.stat().st_size for f in Path(ref['path']).parent.rglob('*') if f.is_file())
                   for label,ref in row['records'].items()}
            measures=row['measurements'];passed=all(measures['candidate'][k]<measures['old'][k]
                for k in ('wall_ns','thread_cpu_ns')) and sizes['candidate']<=.5*sizes['old']
            pairs.append(dict(comparison=reference(path),measurements=measures,output_bytes=sizes,performance_passed=passed))
        result.update(all_passed=True,exact_collected_test_coverage=True,pairs=pairs,
            performance_screen_passed=all(p['performance_passed'] for p in pairs),
            component_only=True,full_task_speedup_claimed=False)
    except BaseException as exc:
        result['failure']=type(exc).__name__+': '+str(exc)
        raise
    finally:
        result['wall_sec']=time.monotonic()-start
        result['source_changed']=[p for p,h in source['canonical_source_sha256'].items() if reference(p)['sha256']!=h]
        result['fixture_bytes_unchanged']=all(reference(r['path'])==r for r in fixtures)
        if result['source_changed'] or not result['fixture_bytes_unchanged']:result['all_passed']=False
        storage.validate(O,expected=binding);write_new(O/'results.json',result)
    print(json.dumps(dict(results=reference(O/'results.json'),all_passed=result['all_passed'],
        performance_screen_passed=result['performance_screen_passed'],executed=result['executed'])))

if __name__=='__main__':main()
