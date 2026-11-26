"""Finite audit-only regression; default describes preparation, never launches.

--run requires the existing kernel-isolated runner with a fresh verified SSD
output. No production reviewer, hardware, ROS, GPU or MuJoCo is imported.
"""
import argparse
import ast
from copy import deepcopy
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import tempfile
import time

HERE = Path(__file__).resolve().parent
INPUTS = HERE/'regression_inputs.json'
SSD_ROOT = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller')
WALL_SEC = 30.


def require(ok, message):
    if not ok:
        raise ValueError(message)


def reference(path):
    path=Path(path)
    require(path.is_absolute() and path.resolve(strict=True)==path,'canonical input path required')
    raw=path.read_bytes()
    return dict(path=str(path),sha256=hashlib.sha256(raw).hexdigest())


def checked_path(ref):
    path=Path(ref['path'])
    require(reference(path)==ref,'frozen source/evidence SHA differs: '+str(path))
    return path


def read(ref):
    raw=checked_path(ref).read_bytes()
    require(hashlib.sha256(raw).hexdigest()==ref['sha256'],'input changed during read')
    return json.loads(raw)


def write_new(path, record):
    raw=(json.dumps(record,sort_keys=True,ensure_ascii=False,allow_nan=False,indent=2)+'\n').encode()
    with path.open('xb') as stream:
        stream.write(raw)
    require(path.read_bytes()==raw,'result readback differs')


def historical_fixture(plan):
    """Bind the actual1404/run07 import to its actual default-off manifest."""
    summary=read(plan['historical_summary']);criterion=read(plan['historical_criteria'])
    active=read(plan['active_manifest']);default=read(plan['execution_manifest'])
    stripped=dict(active);stripped.pop('production_candidate_record')
    require(default==stripped,'default-off1403 did more than remove explicit candidate selection')
    require(summary['all_passed'] is True and summary['source_manifest']==plan['active_manifest']
        and criterion['source_manifest']==plan['active_manifest']
        and criterion['defaultoff_manifest']==plan['execution_manifest'],
        'original actual loader summary/criteria differs')
    row=summary['groups'][7];iso=read(plan['historical_isolation']);command=read(plan['historical_command'])
    require(row['test_file']=='test_graph_ipc_wall_budget.py' and row['passed'] is True
        and row['source_manifest']==plan['execution_manifest'] and row['isolation']==plan['historical_isolation']
        and row['isolation_summary']==iso and iso['passed'] is True and iso['returncode']==0
        and iso['source_manifest_sha256']==plan['execution_manifest']['sha256']
        and not iso['source_changed'] and not iso['import_violations'] and not iso['boundary_attempts']
        and iso['sandbox']['private_namespace_verified'] is True
        and iso['seccomp']['installed'] is True and iso['seccomp']['network_syscalls_permitted'] is False
        and command['hardware_access'] is False and command['production_writable'] is False
        and command['network_permitted'] is False
        and command['manifest']==plan['execution_manifest']['path']
        and command['manifest_sha256']==plan['execution_manifest']['sha256'],
        'actual historical run07 manifest/isolation/command binding differs')
    audit=read(plan['historical_audit'])
    require(audit['complete'] is True and not audit['violations'],'actual historical import audit incomplete')
    hits=[item for item in audit['sources'] if item['path']==plan['original_import_path']]
    require(len(hits)==1 and hits[0]['pid']==audit['pid'] and hits[0]['category']=='project',
        'actual historical source import absent or ambiguous')
    require(hits[0]['sha256']==hits[0]['expected_sha256']==plan['historical_source_sha256']
        ==default['canonical_source_sha256'][plan['original_import_path']],
        'historical actual recorded/expected/own-manifest SHA differs')
    return deepcopy(hits[0])


def actual_declared_resolver(plan):
    """Validate real1621 plan metadata and original bytes, without live-code qualification."""
    transition=read(plan['archive_source_plan'])
    require(transition['previous_source']==plan['archive_predecessor_manifest']
        and transition['source']==plan['archive_after_manifest'],'actual source plan lineage differs')
    before=read(transition['previous_source']);after=read(transition['source'])
    old,new=before['canonical_source_sha256'],after['canonical_source_sha256']
    changed={path for path in old.keys() & new.keys() if old[path]!=new[path]}
    added=set(new)-set(old)
    require(not set(old)-set(new) and changed==set(transition['before'])
        =={item['path'] for item in transition['changed']}==set(plan['expected_changed_paths'])
        and added=={item['path'] for item in transition['added']}==set(plan['expected_added_paths']),
        'actual source plan exact changed/added inventory differs')
    require(before['production_unchanged'] is after['production_unchanged'] is True
        and {k:v for k,v in before.items() if k!='canonical_source_sha256'}
            =={k:v for k,v in after.items() if k!='canonical_source_sha256'},
        'actual source plan changed production/selection metadata')
    for item in transition['changed']+transition['added']:
        require(new[item['path']]==item['sha256'],'actual declared new SHA differs from after manifest')
    for path,archive in transition['before'].items():
        require(archive['sha256']==old[path],'declared archive SHA differs from predecessor source')
        checked_path(archive)
    require(transition['before'][plan['original_import_path']]==plan['historical_archive'],
        'actual historical archive path/SHA differs')

    def resolver(manifest_path, *, reference, checked_path):
        require(Path(manifest_path)==Path(plan['execution_manifest']['path']),
            'real fixture resolver accepts only this actual execution manifest')
        executed=read(plan['execution_manifest'])['canonical_source_sha256']
        result={}
        for path,archive in transition['before'].items():
            if executed.get(path)==old[path]:
                result[path]=checked_path(archive)
        return result
    return resolver


def run(plan, input_ref):
    began=time.monotonic()
    require(os.environ.get('INTEGRATED_SANDBOX')=='1','existing isolated runner required')
    host_ns=os.environ.get('INTEGRATED_HOST_NET_NS')
    require(host_ns and os.readlink('/proc/self/ns/net')!=host_ns,'actual isolated network namespace required')
    output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    require(output.is_absolute() and output.resolve(strict=True)==output and SSD_ROOT in output.parents
        and Path(os.environ['INTEGRATED_EXPERIMENT_ROOT'])==SSD_ROOT,'runner-bound verified SSD output required')
    require(not any((output/name).exists() for name in ('criteria.json','results.json')),
        'fresh regression output required; no overwrite/retry of an old output')
    require(reference(Path(__file__).resolve())==plan['runner'],'runner source differs')
    helper_path=checked_path(plan['helper'])
    spec=importlib.util.spec_from_file_location('frozen_loader_history_provenance',helper_path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    verify=module.verify_historical_loader_import
    source=historical_fixture(plan);real_resolver=actual_declared_resolver(plan)
    immutable_keys=['helper','runner','historical_summary','historical_criteria','active_manifest',
        'execution_manifest','historical_isolation','historical_command','historical_audit',
        'archive_source_plan','archive_predecessor_manifest','archive_after_manifest',
        'historical_archive','original_reviewer','candidate_reviewer']
    for key in immutable_keys:
        checked_path(plan[key])
    cases=[]
    def deadline():
        require(time.monotonic()-began<WALL_SEC,'finite regression wall budget reached')
    def execute(name,fn):
        deadline();start=time.monotonic()
        try:
            proof=fn();deadline()
            cases.append(dict(name=name,passed=True,wall_sec=time.monotonic()-start,proof=proof))
        except Exception as exc:
            cases.append(dict(name=name,passed=False,wall_sec=time.monotonic()-start,
                error=type(exc).__name__+': '+str(exc)))
    def call(row,manifest,resolver,ref=reference):
        return verify(row,manifest,reference=ref,checked_path=checked_path,
            revision_archive_sources=resolver)
    def rejected(fn):
        try:fn()
        except (ValueError,FileNotFoundError) as exc:
            return dict(rejected=True,exception=type(exc).__name__,message=str(exc))
        raise AssertionError('invalid historical evidence was accepted')
    def real_positive():
        proof=call(source,plan['execution_manifest'],real_resolver)
        require(proof['archived'] is True and proof['verified_bytes']==plan['historical_archive']
            and proof['original_import_path']==plan['original_import_path']
            and proof['recorded_sha256']==plan['historical_source_sha256']
            and proof['historical_test_reexecuted'] is False
            and proof['current_code_equivalence_claimed'] is False,
            'actual archived source attribution differs')
        return proof
    write_new(output/'criteria.json',dict(schema=1,kind='finite_historical_loader_provenance_regression',
        inputs=input_ref,helper=plan['helper'],runner=plan['runner'],expected_case_count=13,
        soft_wall_budget_sec=WALL_SEC,outer_watchdog_required=True,hardware_connected=False,
        historical_loader_checks_reexecuted=False,physical_steps=0,original32_check_call_asts_preserved=True))
    execute('actual1404_run07_own_manifest_and1621_predecessor_archive',real_positive)
    with tempfile.TemporaryDirectory(prefix='loader_provenance_',dir=str(output)) as scratch:
        scratch=Path(scratch)
        def fixture(name,current=b'new source'):
            root=scratch/name;root.mkdir()
            p=root/'original.py';a=root/'before.py';m=root/'manifest.json'
            p.write_bytes(current);a.write_bytes(b'historical source')
            old=reference(a)['sha256']
            m.write_text(json.dumps(dict(schema=1,canonical_source_sha256={str(p):old})))
            row=dict(path=str(p),sha256=old,expected_sha256=old,category='project')
            return root,p,a,m,row
        def mapping(p,a):
            return lambda manifest_path,**kwargs:{str(p):a}
        def current_equal():
            _,p,a,m,row=fixture('current_equal',b'historical source')
            def forbidden(*args,**kwargs):raise AssertionError('archive resolver used for unchanged current file')
            proof=call(row,reference(m),forbidden);require(proof['archived'] is False,'unchanged source archived')
            return dict(archived=False)
        execute('current_bytes_match_own_manifest',current_equal)
        def missing_current():
            _,p,a,m,row=fixture('missing_current');p.unlink()
            proof=call(row,reference(m),mapping(p,a))
            require(proof['archived'] is True and proof['current_source'] is None,'missing original source fabricated')
            return dict(archived=True,current_source=None)
        execute('missing_current_with_declared_exact_archive',missing_current)
        def sha_replacement():
            _,p,a,m,row=fixture('sha_replacement');new=reference(p)['sha256']
            row.update(sha256=new,expected_sha256=new)
            return rejected(lambda:call(row,reference(m),mapping(p,a)))
        execute('recorded_and_expected_SHA_replacement_rejected',sha_replacement)
        def mismatched_expected():
            _,p,a,m,row=fixture('expected_mismatch');row['expected_sha256']='0'*64
            return rejected(lambda:call(row,reference(m),mapping(p,a)))
        execute('recorded_expected_mismatch_rejected',mismatched_expected)
        def missing_archive():
            _,p,a,m,row=fixture('missing_archive')
            return rejected(lambda:call(row,reference(m),lambda manifest_path,**kwargs:{}))
        execute('undeclared_archive_mapping_rejected',missing_archive)
        def wrong_archive():
            _,p,a,m,row=fixture('wrong_archive');a.write_bytes(b'wrong old version')
            return rejected(lambda:call(row,reference(m),mapping(p,a)))
        execute('wrong_archive_bytes_rejected',wrong_archive)
        def relative_archive():
            _,p,a,m,row=fixture('relative_archive')
            return rejected(lambda:call(row,reference(m),mapping(p,Path('before.py'))))
        execute('relative_archive_path_rejected',relative_archive)
        def symlink_archive():
            root,p,a,m,row=fixture('symlink_archive');link=root/'alias.py';link.symlink_to(a)
            return rejected(lambda:call(row,reference(m),mapping(p,link)))
        execute('symlink_archive_path_rejected',symlink_archive)
        def manifest_change():
            _,p,a,m,row=fixture('manifest_change');frozen=reference(m)
            def changed(*args,**kwargs):
                m.write_text(m.read_text()+'\n');return {str(p):a}
            return rejected(lambda:call(row,frozen,changed))
        execute('manifest_change_during_resolution_rejected',manifest_change)
        def archive_change():
            _,p,a,m,row=fixture('archive_change')
            def raced(path):
                ref=reference(path)
                if Path(path)==a:a.write_bytes(b'changed after reference')
                return ref
            return rejected(lambda:call(row,reference(m),mapping(p,a),ref=raced))
        execute('archive_change_after_reference_rejected',archive_change)
        def wrong_original_path():
            root,p,a,m,row=fixture('wrong_original_path');row['path']=str(root/'unfrozen.py')
            return rejected(lambda:call(row,reference(m),mapping(p,a)))
        execute('original_path_not_frozen_rejected',wrong_original_path)
        def original_predicates():
            def calls(ref):
                tree=ast.parse(checked_path(ref).read_text())
                return [ast.dump(n,include_attributes=False) for n in ast.walk(tree)
                    if isinstance(n,ast.Call) and isinstance(n.func,ast.Name) and n.func.id=='check']
            a,z=calls(plan['original_reviewer']),calls(plan['candidate_reviewer'])
            require(len(a)==len(z)==32 and a==z,'original32 check AST changed')
            return dict(original_check_count=32,check_call_ast_exact=True,reviewers_imported=False)
        execute('original32_predicate_call_AST_exact',original_predicates)
    unchanged=True;closing_error=None
    try:
        deadline();checked_path(input_ref)
        for key in immutable_keys:checked_path(plan[key])
    except Exception as exc:
        unchanged=False;closing_error=type(exc).__name__+': '+str(exc)
    complete=len(cases)==13 and all(case['passed'] for case in cases) and unchanged
    write_new(output/'results.json',dict(schema=1,all_passed=complete,executed=len(cases),expected=13,
        cases=cases,source_evidence_rechecked_unchanged=unchanged,closing_error=closing_error,
        wall_sec=time.monotonic()-began,inputs=input_ref,helper=plan['helper'],runner=plan['runner'],
        hardware_connected=False,physical_steps=0,historical_loader_checks_reexecuted=False,
        original32_check_call_asts_unchanged=True,physical_contact_acceptance_changed=False,
        full_task_success_claimed=False,missing_graph_summary_fabricated=False))
    if not complete:raise RuntimeError('finite historical provenance regression failed or incomplete')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inputs',type=Path,default=INPUTS)
    parser.add_argument('--run',action='store_true')
    args=parser.parse_args()
    input_ref=reference(args.inputs.resolve());plan=read(input_ref)
    if not args.run:
        print(json.dumps(dict(prepared_only=True,executed=False,inputs=input_ref,
            cases=13,physical_steps=0,hardware_connected=False,existing_isolated_runner_required=True)))
        return
    run(plan,input_ref)


if __name__=='__main__':
    main()
