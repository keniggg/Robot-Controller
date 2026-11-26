"""Plan by default; finite isolated candidate clock tests and retained controls."""
import argparse
import copy
import json
from pathlib import Path
import shutil
import sys
import time
import xml.etree.ElementTree as ET

W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
B=W/'.runtime/simulation_resume_r1017'
D=B/'staging_resume_r1539/clock_atomic_r1559'
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
O=C/'clock_atomic_checks_r1561'
M=C/'source_manifest_r1521.json'
SOURCE_SHA='cbe6e048db8ddf56cdc96dd16dc8d524eba4878e81d071aeae9fb7cd49f55348'
CONTINUE=C/'continue_r1539/authorization.json'
CONTINUE_SHA='5fb79ff6d198df55af801b830856681153bc84be340be0e158696c412ac64b73'
RESUME=C/'resume_r1513/authorization.json'
RETAINED=W/'simulation_validation/test_completion_source_poll.py'
CPUS=[6,7]
sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,checked_path,write_new
from simulation_validation.isolation import _storage,run_isolated
from simulation_validation.batch import resources


def need(value,message):
    if not value:raise ValueError(message)


def control():
    need(reference(M)['sha256']==SOURCE_SHA,'source1521 changed')
    need(reference(CONTINUE)['sha256']==CONTINUE_SHA,'continue1539 changed')
    current=json.loads((C/'checkpoint/PAUSED.json').read_bytes())
    need(current.get('user_paused') is False and current.get('resume')==reference(RESUME)
        and current.get('new_user_deadline') is None and current.get('timed_pause_request') is None,
        'pause/resume/deadline changed')
    continued=json.loads(CONTINUE.read_bytes())
    need(continued['source_manifest']==reference(M) and continued['existing_resume']==reference(RESUME),
        'continued source or resume binding differs')
    return continued


def audit_phase(root,iso,manifest_ref,required):
    need(iso['passed'] is True and iso['returncode']==0
        and iso['source_manifest_sha256']==manifest_ref['sha256'] and not iso['source_changed']
        and not iso['import_violations'] and not iso['boundary_attempts'],'isolated phase failed')
    command=json.loads((root/'command.json').read_bytes())
    need(command['manifest']==manifest_ref['path'] and command['manifest_sha256']==manifest_ref['sha256']
        and command['cpus']==CPUS and command['hardware_access'] is False
        and command['network_permitted'] is False and command['production_writable'] is False,
        'actual command isolation differs')
    files=sorted(root.glob('imports.*.json'));need(files and len(files)==iso['imported_source_audits'],'missing import audits')
    canonical=json.loads(checked_path(manifest_ref).read_bytes())['canonical_source_sha256'];actual={}
    for p in files:
        audit=json.loads(p.read_bytes());need(audit['complete'] is True and not audit['violations'],'incomplete import audit')
        for item in audit['sources']:
            need(item['sha256']==item['expected_sha256']==reference(item['path'])['sha256'],'actual source bytes changed')
            if item['category']=='project':need(canonical.get(item['path'])==item['sha256'],'unfrozen project import')
            actual[item['path']]=item['sha256']
    need(all(actual.get(r['path'])==r['sha256'] for r in required),'required candidate/test was not actually imported')
    return dict(command=reference(root/'command.json'),isolation=reference(root/'isolation_result.json'),
        actual_imports=[reference(p) for p in files])


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation',choices=('plan','run'),nargs='?',default='plan')
    parser.add_argument('--expected-preparation-sha256',required=True)
    args=parser.parse_args()
    continued=control();prep_ref=reference(D/'PREPARATION.json')
    need(prep_ref['sha256']==args.expected_preparation_sha256,'preparation hash differs')
    prep=json.loads(checked_path(prep_ref).read_bytes())
    need(prep['source_manifest']==reference(M),'candidate base source differs')
    additions=prep['additional_sources'];tests=prep['test_files'];ids=prep['expected_case_ids']
    need(1<=len(additions)<=4 and len({x['path'] for x in additions})==len(additions),'finite unique additional sources required')
    need(reference(RETAINED) in tests and prep['candidate'] in additions,'original completion controls or candidate omitted')
    need(2<=len(tests)<=4 and len({x['path'] for x in tests})==len(tests),'finite unique test files required')
    need(25<len(ids)<=80 and len(ids)==len(set(ids)),'finite exact test IDs required')
    source=json.loads(M.read_bytes());manifest=copy.deepcopy(source)
    for path,sha in source['canonical_source_sha256'].items():need(reference(path)['sha256']==sha,'frozen source changed: '+path)
    for r in additions:
        p=checked_path(r)
        need(D in p.parents and p.resolve()==p and p.suffix=='.py' and p.stat().st_size<=1024**2,
            'candidate source escapes finite staging scope')
        need(r['path'] not in manifest['canonical_source_sha256'],'test source replaces a canonical file')
        manifest['canonical_source_sha256'][r['path']]=r['sha256']
    for r in tests:
        checked_path(r);need(manifest['canonical_source_sha256'].get(r['path'])==r['sha256'],'test file not frozen')
    storage,binding=_storage(O,'ssd');need(binding==continued['storage_binding'],'SSD binding changed')
    resource=resources()
    need(set(CPUS)<=set(resource['affinity']) and resource['memory']['MemAvailable']>=4*1024**3
        and resource['cpu_quota_us'] in (None,'-1'),'two-CPU finite test budget unavailable')
    need(shutil.disk_usage(C).free>=20*1024**3,'SSD reserve below20GiB')
    plan=dict(schema=1,kind='finite_async_clock_publication_candidate_tests',helper=reference(__file__),
        preparation=prep_ref,source_manifest=reference(M),user_resume=reference(RESUME),continuation=reference(CONTINUE),
        candidate=prep['candidate'],additional_sources=additions,test_files=tests,expected_case_ids=ids,
        cpus=CPUS,maximum_workers=1,collection_timeout_sec=30.,execution_timeout_sec=90.,
        resources=resource,storage_binding=binding,original_completion_controls=reference(RETAINED),
        production_sources_modified=False,network_permitted=False,hardware_connected=False,
        physical_steps=0,full_task_started=False,original_deadlines_and_thresholds_unchanged=True,
        tests_are_constructed_clock_components=True,automatic_retry=False)
    if args.operation=='plan':print(json.dumps(plan,ensure_ascii=False,indent=2));return 0
    O.mkdir();write_new(O/'test_source_manifest.json',manifest);test_ref=reference(O/'test_source_manifest.json')
    plan['test_source_manifest']=test_ref;write_new(O/'criteria.json',plan)
    result=dict(schema=1,all_passed=False,collected=0,executed=0,criteria=reference(O/'criteria.json'),
        source_manifest=reference(M),candidate=prep['candidate'],physical_steps=0,hardware_connected=False,
        full_task_started=False,automatic_retry=False,source_changed=[])
    began=time.monotonic()
    try:
        argv=['-m','pytest','-q','-p','no:cacheprovider','--disable-warnings','--rootdir',str(W)]
        files=[r['path'] for r in tests]
        control();storage.validate(O,expected=binding)
        col=run_isolated(O/'collect',O/'test_source_manifest.json',argv+['--collect-only']+files,cpus=CPUS,timeout_sec=30.)
        result['collection']=audit_phase(O/'collect',col,test_ref,tests)
        prefixes=tuple(str(Path(r['path']).relative_to(W))+'::' for r in tests)
        actual=[line.strip() for line in (O/'collect/stdout.log').read_text().splitlines() if line.startswith(prefixes)]
        result['collected']=len(actual);result['actual_collected_ids']=actual
        need(actual==ids,'actual collected test IDs differ, duplicated or missing')
        control();storage.validate(O,expected=binding);checked_path(prep_ref)
        for r in additions+tests:checked_path(r)
        run=run_isolated(O/'run',O/'test_source_manifest.json',argv+['--basetemp',str(O/'run/pytest_tmp'),
            '--junitxml',str(O/'run/junit.xml')]+files,cpus=CPUS,timeout_sec=90.)
        result['execution']=audit_phase(O/'run',run,test_ref,additions+tests)
        xml=ET.parse(O/'run/junit.xml');cases=list(xml.iter('testcase'))
        actual_junit=[row.get('classname','')+'::'+row.get('name','') for row in cases]
        def junit_key(node):
            pieces=node.split('::');return pieces[0][:-3].replace('/','.')+''.join('.'+s for s in pieces[1:-1])+'::'+pieces[-1]
        counts={name:len(list(xml.iter(tag))) for name,tag in [('failures','failure'),('errors','error'),('skipped','skipped')]}
        result.update(executed=len(cases),actual_junit_ids=actual_junit,junit=reference(O/'run/junit.xml'),**counts)
        need(actual_junit==[junit_key(node) for node in ids] and not any(counts.values()),'execution coverage/failure/skip differs')
        result.update(all_passed=True,exact_collected_test_coverage=True)
    except BaseException as exc:
        result['failure']=type(exc).__name__+': '+str(exc)
        raise
    finally:
        result['wall_sec']=time.monotonic()-began
        result['source_changed']=[p for p,h in source['canonical_source_sha256'].items() if reference(p)['sha256']!=h]
        if result['source_changed']:result['all_passed']=False
        storage.validate(O,expected=binding);write_new(O/'results.json',result)
    print(json.dumps(dict(all_passed=result['all_passed'],collected=result['collected'],executed=result['executed'],results=reference(O/'results.json'))))
    return 0 if result['all_passed'] else 2


if __name__=='__main__':raise SystemExit(main())
