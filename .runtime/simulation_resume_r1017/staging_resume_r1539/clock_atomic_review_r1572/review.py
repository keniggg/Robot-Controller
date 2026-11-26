"""Read-only correction of1561 aggregation; never import or rerun its tests."""
import argparse
import ast
import copy
import difflib
import hashlib
import json
from pathlib import Path
import sys
import textwrap
import xml.etree.ElementTree as ET

W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
OLD=C/'clock_atomic_checks_r1561'
OUT=C/'clock_atomic_review_r1572'
D=Path(__file__).resolve().parent
SOURCE=C/'source_manifest_r1521.json'
ORIGINAL=W/'src/alicia_flexible_grasp_supervisor/scripts/motion_gateway_node.py'
ADAPTER=W/'simulation_validation/completion_source_poll.py'
ITER='for _ in range(251):'
ITER_NEW='for _ in _isolated_completion_polls(self, lease, started, deadline):'
QUERY='            states = lease.query()\n'
CHECK='            _isolated_completion_check_deadline(self, lease, started, deadline)\n'
HANDLER_SHA='46885b9e223e51eeaeae9a7e08142cdc43f907dcc6040e7a7112c24f106ea652'
sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,checked_path,write_new
from simulation_validation.isolation import _storage


def need(value,message):
    if not value:raise ValueError(message)


def read(path):
    return json.loads(Path(path).read_bytes())


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation',nargs='?',choices=('plan','run'),default='plan')
    parser.add_argument('--expected-inputs-sha256',required=True)
    args=parser.parse_args()
    inputs_ref=reference(D/'INPUTS.json');need(inputs_ref['sha256']==args.expected_inputs_sha256,'review input manifest changed')
    inputs=read(D/'INPUTS.json')
    for ref in inputs['protected_files']:checked_path(ref)
    source=read(SOURCE);old=read(OLD/'results.json');criteria=read(OLD/'criteria.json')
    need(old['all_passed'] is False and old['failure']=='ValueError: actual source bytes changed'
        and old['collected']==35 and old['executed']==0 and not old['source_changed'],
        'original failure not preserved or different failure')
    need(old['criteria']==reference(OLD/'criteria.json') and old['source_manifest']==reference(SOURCE)
        ==criteria['source_manifest'] and criteria['cpus']==[6,7], 'original provenance differs')
    prep=json.loads(checked_path(criteria['preparation']).read_bytes())
    ids=criteria['expected_case_ids'];need(ids==prep['expected_case_ids'] and len(ids)==len(set(ids))==35,'exact35 inventory differs')
    need(criteria['candidate']==prep['candidate'] and criteria['test_files']==prep['test_files']
        and criteria['additional_sources']==prep['additional_sources'],'candidate/test scope differs')
    manifest_ref=criteria['test_source_manifest'];manifest=json.loads(checked_path(manifest_ref).read_bytes())
    expected=copy.deepcopy(source)
    for ref in criteria['additional_sources']:
        checked_path(ref);need(ref['path'] not in expected['canonical_source_sha256'],'test overwrote canonical source')
        expected['canonical_source_sha256'][ref['path']]=ref['sha256']
    need(manifest==expected,'test manifest changed beyond the two staged files')
    need(len(criteria['additional_sources'])==2,'unexpected candidate source count')
    need(source['canonical_source_sha256'][str(ORIGINAL)]==reference(ORIGINAL)['sha256']
        and source['canonical_source_sha256'][str(ADAPTER)]==reference(ADAPTER)['sha256'],
        'original/adapter sources changed')

    # Independent text and AST derivation; never import completion_source_poll.
    raw=ORIGINAL.read_text();tree=ast.parse(raw)
    handlers=[n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name=='_record_completed_controller_reference']
    need(len(handlers)==1,'original callback not unique')
    fn=handlers[0];before=textwrap.dedent(''.join(raw.splitlines(True)[fn.lineno-1:fn.end_lineno]))
    need(hashlib.sha256(before.encode()).hexdigest()==HANDLER_SHA
        and before.count(ITER)==before.count(QUERY)==1 and CHECK not in before,'original callback anchors differ')
    after=before.replace(ITER,ITER_NEW).replace(QUERY,QUERY+CHECK)
    rolled=ast.parse(after)
    loops=[n for n in ast.walk(rolled) if isinstance(n,ast.For) and isinstance(n.iter,ast.Call)
        and isinstance(n.iter.func,ast.Name) and n.iter.func.id=='_isolated_completion_polls']
    need(len(loops)==1,'derived poll loop differs');loop=loops[0]
    need(ast.dump(loop.body[0],include_attributes=False)==ast.dump(ast.parse('states = lease.query()').body[0],include_attributes=False)
        and ast.dump(loop.body[1],include_attributes=False)==ast.dump(ast.parse(CHECK.strip()).body[0],include_attributes=False),
        'derived deadline guard not immediately after original query')
    loop.iter=ast.parse('range(251)',mode='eval').body;del loop.body[1]
    normalized=ast.dump(rolled,include_attributes=False)
    need(normalized==ast.dump(ast.parse(before),include_attributes=False),'other original callback AST changed')
    derived_sha=hashlib.sha256(after.encode()).hexdigest()
    expected_patch=''.join(difflib.unified_diff(before.splitlines(True),after.splitlines(True),
        fromfile='original_completion',tofile='isolated_completion'))
    generated=[];phase_proofs={}
    for phase in ('collect','run'):
        root=OLD/phase;iso=read(root/'isolation_result.json');command=read(root/'command.json')
        need(iso['passed'] is True and iso['returncode']==0 and not iso['source_changed']
            and not iso['import_violations'] and not iso['boundary_attempts']
            and iso['source_manifest_sha256']==manifest_ref['sha256']
            and iso['sandbox']['private_namespace_verified'] is True
            and iso['seccomp']['installed'] is True and iso['seccomp']['network_syscalls_permitted'] is False,
            'actual test isolation failed')
        need(command['manifest']==manifest_ref['path'] and command['manifest_sha256']==manifest_ref['sha256']
            and command['cpus']==[6,7] and command['hardware_access'] is False
            and command['network_permitted'] is False and command['production_writable'] is False,
            'actual test command differs')
        files=sorted(root.glob('imports.*.json'));need(files and len(files)==iso['imported_source_audits'],'import audit count differs')
        bootstrap=read(root/'bootstrap_manifest.json');actual={}
        for p in files:
            audit=read(p);need(audit['complete'] is True and not audit['violations'],'incomplete import audit')
            for item in audit['sources']:
                path=Path(item['path']);actual_ref=reference(path)
                need(actual_ref['sha256']==item['sha256'],'executed source bytes changed')
                category=item['category']
                if category=='generated_fixture':
                    need(phase=='run' and path.resolve()==path and root/'pytest_tmp' in path.parents
                        and path.name=='isolated_record_completed_controller_reference.py' and path.parent.name=='candidate'
                        and item['expected_sha256'] is None and item['label']=='exec'
                        and item['pid']==audit['pid']==iso['sandbox']['pid']
                        and path.read_bytes()==after.encode() and item['sha256']==derived_sha,
                        'generated file escapes exact original completion derivative scope')
                    cfg_path=path.parent/'configuration.json';cfg=read(cfg_path)
                    need(cfg['candidate_source']==actual_ref and cfg['original_source']==reference(ORIGINAL)
                        and cfg['adapter_source']==reference(ADAPTER) and cfg['original_handler_sha256']==HANDLER_SHA
                        and cfg['proof']['ast_edits']==2 and cfg['proof']['all_other_ast_unchanged'] is True
                        and cfg['proof']['original_ast_sha256']==hashlib.sha256(normalized.encode()).hexdigest()
                        and cfg['real_wall_budget_sec']==30. and cfg['original_numeric_half_second_limit']==.5
                        and cfg['hardware_connected'] is False and cfg['production_class_modified'] is False,
                        'generated completion provenance/limits differ')
                    patch=checked_path(cfg['patch'])
                    need(patch==path.parent/'completion_source_poll.patch' and patch.read_text()==expected_patch,
                        'generated completion patch differs')
                    generated.append(dict(source=actual_ref,configuration=reference(cfg_path),patch=reference(patch),
                        audit=reference(p),expected_sha_was_none=True,independent_exact_two_AST_edits_verified=True))
                else:
                    need(category in ('project','runner_bootstrap') and item['expected_sha256']==item['sha256'],
                        'unknown or unfrozen non-generated source')
                    frozen=manifest['canonical_source_sha256'] if category=='project' else bootstrap
                    need(frozen.get(str(path))==item['sha256'],'non-generated source not bound to its executed manifest')
                actual[str(path)]=item['sha256']
        need(all(actual.get(r['path'])==r['sha256'] for r in criteria['additional_sources']+criteria['test_files']),
            'actual candidate/original test imports incomplete')
        phase_proofs[phase]=dict(command=reference(root/'command.json'),isolation=reference(root/'isolation_result.json'),
            actual_imports=[reference(p) for p in files],actual_import_source_count=len(actual))
    paths={row['source']['path'] for row in generated}
    need(len(generated)==len(paths)==22 and paths=={str(p) for p in (OLD/'run/pytest_tmp').glob('*/candidate/isolated_record_completed_controller_reference.py') if p.resolve()==p},
        'generated derivative inventory missing or duplicated')
    prefixes=tuple(str(Path(r['path']).relative_to(W))+'::' for r in criteria['test_files'])
    collected=[s.strip() for s in (OLD/'collect/stdout.log').read_text().splitlines() if s.startswith(prefixes)]
    need(collected==ids==old['actual_collected_ids'],'collected inventory differs')
    xml=ET.parse(OLD/'run/junit.xml');cases=list(xml.iter('testcase'))
    actual_ids=[row.get('classname','')+'::'+row.get('name','') for row in cases]
    def junit_key(node):
        pieces=node.split('::');return pieces[0][:-3].replace('/','.')+''.join('.'+s for s in pieces[1:-1])+'::'+pieces[-1]
    counts={key:len(list(xml.iter(tag))) for key,tag in [('failures','failure'),('errors','error'),('skipped','skipped')]}
    need(len(cases)==35 and actual_ids==[junit_key(node) for node in ids] and not any(counts.values()),
        'actual35 JUnit result differs')
    result=dict(schema=1,all_passed=True,collected=35,executed=35,**counts,
        exact_collected_test_coverage=True,actual_collected_ids=ids,actual_junit_ids=actual_ids,
        candidate=criteria['candidate'],source_manifest=reference(SOURCE),test_source_manifest=manifest_ref,
        criteria=reference(OLD/'criteria.json'),collection=phase_proofs['collect'],execution=phase_proofs['run'],
        junit=reference(OLD/'run/junit.xml'),generated_fixture_evidence=generated,
        original_failure=reference(OLD/'results.json'),original_failure_preserved=True,
        review_inputs=inputs_ref,review_helper=reference(__file__),correction_only=True,
        tests_reexecuted=False,original_executed_case_count=35,new_executed_case_count=0,
        actual_original_test_wall_sec=read(OLD/'run/isolation_result.json')['wall_sec'],
        physical_steps=0,hardware_connected=False,full_task_started=False,automatic_retry=False,
        all_passed_scope='35 previously executed isolated component tests; not full task or hardware')
    for ref in inputs['protected_files']:checked_path(ref)
    result['protected_original_refs_unchanged']=True
    if args.operation=='plan':print(json.dumps(dict(all_passed=True,executed=35,new_executed=0,generated_exact=22)));return 0
    control=read(C/'checkpoint/PAUSED.json')
    need(control['user_paused'] is False and control['resume']==criteria['user_resume'],'current pause/resume differs')
    storage,binding=_storage(OUT,'ssd');need(binding==criteria['storage_binding'],'SSD identity differs')
    OUT.mkdir();result['storage_binding']=binding;write_new(OUT/'results.json',result)
    write_new(OUT/'README.json',dict(summary='1561 pytest35 passed; old host aggregation rejected22 exact generated callback fixtures because their expected SHA is null. Recomputed their exact source text/two-edit AST and all provenance without rerunning tests.',original=reference(OLD/'results.json'),corrected=reference(OUT/'results.json')))
    storage.validate(OUT,expected=binding)
    print(json.dumps(dict(all_passed=True,results=reference(OUT/'results.json'),new_executed_case_count=0)))
    return 0


if __name__=='__main__':raise SystemExit(main())
