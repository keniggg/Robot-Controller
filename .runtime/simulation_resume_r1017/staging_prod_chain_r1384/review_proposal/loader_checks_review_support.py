"""Read-only verification of the actual loader check host schema."""


def verify_loader_checks(binding):
    """Require all actual collection, execution, default-off and probe evidence."""
    root=LOADER_CHECKS.parent
    summary_ref=reference(LOADER_CHECKS)
    summary=json.loads(checked_path(summary_ref).read_bytes())
    active_ref=reference(MANIFEST)
    active=json.loads(checked_path(active_ref).read_bytes())
    criterion_ref=reference(root/'criteria.json')
    criterion=json.loads(checked_path(criterion_ref).read_bytes())
    default_ref=reference(root/'defaultoff_source_manifest.json')
    default=json.loads(checked_path(default_ref).read_bytes())
    expected_default=dict(active)
    selection=expected_default.pop('production_candidate_record')
    _require_review(default==expected_default and selection==binding['record'],
        'default-off manifest changed canonical sources or anything besides removing the explicit selection')
    for item in (summary,criterion):
        _require_review(item.get('schema')==1 and item.get('source_manifest')==active_ref
            and item.get('plan')==reference(LOADER_PLAN)
            and item.get('correction_plan')==reference(LOADER_CORRECTION_PLAN)
            and item.get('probe_correction_plan')==reference(LOADER_PROBE_CORRECTION_PLAN)
            and item.get('worker_fixture_correction_plan')==reference(WORKER_FIXTURE_CORRECTION_PLAN)
            and item.get('production_candidate_record')==selection,
            'loader check source/install/test/probe correction/selection binding differs')
    names=['test_production_candidate_loader.py','test_a_twin_evaluator.py','test_graph_process.py',
        'test_twin_boundary.py','test_closure_phase.py','test_qualification_scan_cache.py',
        'test_simulation_parameter_record.py','test_graph_ipc_wall_budget.py','test_direct_graph_pipe.py']
    files=[reference(W/'simulation_validation'/name) for name in names]
    _require_review(summary.get('all_passed') is True
        and summary.get('criteria')==criterion_ref and summary.get('collection_complete') is True
        and summary.get('exact_collected_test_coverage') is True
        and positive_int(summary.get('total_cases'))
        and summary.get('total_cases')==summary.get('expected_total_cases')
        and summary.get('physical_steps_started_by_checks')==0
        and summary.get('complete_task_passed') is False and summary.get('hardware_connected') is False
        and criterion.get('defaultoff_manifest')==default_ref and criterion.get('files')==files
        and criterion.get('collect_before_execution') is True
        and criterion.get('maximum_parallel_workers')==8 and criterion.get('test_cpu_sets')==list(range(4,12))
        and criterion.get('outer_wall_budget_per_file_sec')==120.
        and criterion.get('expected_new_loader_cases')==64
        and criterion.get('old_441_reexecuted') is False and criterion.get('automatic_retry') is False
        and criterion.get('physical_steps')==0 and criterion.get('hardware_connected') is False,
        'loader checks failed, incomplete, changed their finite scope or omitted declared consumers')
    for ref in [*files,reference(LOADER_CHECK_RUNNER),reference(LOADER_REAL_PROBE)]:
        _require_review(active['canonical_source_sha256'].get(ref['path'])==ref['sha256'],
            'loader check actual executable was not frozen under the active source: '+ref['path'])

    def load_inside(ref, expected):
        _require_review(ref==reference(expected),'loader evidence reference/expected output path differs: '+str(expected))
        path=checked_path(ref)
        _require_review(root in path.parents and path.resolve(strict=True)==path,
            'loader evidence escapes its exact canonical checks output')
        return json.loads(path.read_bytes())

    def isolated(row,output,manifest_ref,tail):
        iso_ref=reference(output/'isolation_result.json')
        iso=load_inside(row.get('isolation'),output/'isolation_result.json')
        command_ref=reference(output/'command.json')
        command=load_inside(command_ref,output/'command.json')
        _require_review(row.get('source_manifest')==manifest_ref and row.get('passed') is True
            and row.get('isolation_summary')==iso
            and iso.get('passed') is True and iso.get('returncode')==0
            and iso.get('source_manifest_sha256')==manifest_ref['sha256']
            and not iso.get('source_changed') and not iso.get('import_violations') and not iso.get('boundary_attempts')
            and iso.get('sandbox',{}).get('private_namespace_verified') is True
            and iso.get('seccomp',{}).get('installed') is True
            and iso.get('seccomp',{}).get('network_syscalls_permitted') is False
            and command.get('manifest')==manifest_ref['path']
            and command.get('manifest_sha256')==manifest_ref['sha256']
            and command.get('output')==str(output) and command.get('timeout_sec')==120.
            and command.get('hardware_access') is False and command.get('production_writable') is False
            and command.get('network_permitted') is False
            and isinstance(command.get('command'),list) and command['command'][-len(tail):]==tail,
            'actual loader collect/run/probe command, isolation or source binding failed')
        audits=sorted(output.glob('imports.*.json'))
        _require_review(audits and len(audits)==iso.get('imported_source_audits'),
            'actual loader import audits absent or count differs')
        verified={}
        for path in audits:
            audit=load_inside(reference(path),path)
            _require_review(audit.get('complete') is True and not audit.get('violations'),
                'actual loader import audit incomplete')
            for source in audit.get('sources',[]):
                p=source['path'];sha=source.get('sha256')
                _require_review(sha==source.get('expected_sha256') and reference(p)['sha256']==sha,
                    'loader check actually imported different source bytes: '+p)
                if source.get('category')=='project':
                    _require_review(active['canonical_source_sha256'].get(p)==sha,
                        'loader check actual project import was not frozen: '+p)
                    verified[p]=reference(p)
                else:
                    _require_review(source.get('category')=='runner_bootstrap'
                        and output/'bootstrap' in Path(p).parents,
                        'unknown loader check import source category/root')
        return dict(isolation=iso_ref,command=command_ref,imports=[reference(p) for p in audits],
            actual_project_sources=verified)

    def inventory(ref,output,name):
        data=load_inside(ref,output/'test_inventory.json')
        ids=data.get('collected_case_ids')
        _require_review(isinstance(ids,list) and ids and all(isinstance(x,str)
            and x.startswith('simulation_validation/'+name+'::') for x in ids)
            and len(ids)==len(set(ids)) and data.get('collected')==len(ids)
            and data.get('exitstatus')==0 and data.get('source_manifest')==default_ref['path']
            and data.get('physical_steps_started_by_runner')==0 and data.get('hardware_connected') is False,
            'actual loader collect/run inventory changed file, source, count or exit status')
        return ids

    def junit_key(nodeid):
        parts=nodeid.split('::')
        return parts[0][:-3].replace('/','.')+''.join('.'+p for p in parts[1:-1])+'::'+parts[-1]

    collected_ref=reference(root/'collected_cases.json')
    collected=load_inside(summary.get('collected'),root/'collected_cases.json')
    collect_rows=collected.get('groups');run_rows=summary.get('groups')
    _require_review(isinstance(collect_rows,list) and isinstance(run_rows,list)
        and [r.get('test_file') for r in collect_rows]==names
        and [r.get('test_file') for r in run_rows]==names
        and collected.get('collection_complete') is True and collected.get('exact_distinct') is True,
        'loader exact nine collect/run file assignments incomplete or duplicated')
    all_ids=[];actual_junit=[];group_proofs=[]
    for index,(name,collect_row,run_row) in enumerate(zip(names,collect_rows,run_rows)):
        collect_output=root/('collect_%02d'%index);run_output=root/('run_%02d'%index)
        _require_review(collect_row.get('output')==str(collect_output)
            and run_row.get('output')==str(run_output),
            'loader collect/run owner output differs')
        collect_iso=isolated(collect_row,collect_output,default_ref,
            [str(LOADER_CHECK_RUNNER),'--test-file',name,'--collect-only'])
        run_iso=isolated(run_row,run_output,default_ref,[str(LOADER_CHECK_RUNNER),'--test-file',name])
        ids=inventory(collect_row.get('collected_nodeids'),collect_output,name)
        run_ids=inventory(run_row.get('run_inventory'),run_output,name)
        expected_ids=[junit_key(x) for x in ids]
        expected=load_inside(run_row.get('collected_junit_ids'),root/('expected_junit_%02d.json'%index))
        _require_review(run_ids==ids and run_row.get('collected_nodeids')==collect_row.get('collected_nodeids')
            and all(row.get('nodeids')==ids and row.get('case_ids')==expected_ids
                and row.get('cases')==len(ids) for row in (collect_row,run_row))
            and expected==dict(kind='expected_junit_ids_derived_from_actual_collected_nodeids',
                nodeids=ids,case_ids=expected_ids)
            and run_row.get('exact_group_coverage') is True,
            'loader run/collection IDs or actual-derived JUnit mapping differ')
        xml_ref=run_row.get('junit');xml=checked_path(xml_ref)
        _require_review(xml_ref==reference(run_output/'junit.xml'),
            'loader JUnit path or bytes differ')
        cases=list(__import__('xml.etree.ElementTree',fromlist=['parse']).parse(xml).getroot().iter('testcase'))
        actual=[case.get('classname','')+'::'+case.get('name','') for case in cases]
        _require_review(cases and len(actual)==len(set(actual))
            and not any(any(child.tag in ('failure','error','skipped') for child in case) for case in cases)
            and collections.Counter(actual)==collections.Counter(expected_ids)
            and run_row.get('actual_junit_ids')==actual
            and run_row.get('junit_counts')==dict(tests=len(ids),failures=0,errors=0,skipped=0),
            'loader actual JUnit failures/errors/skips or missing/duplicate test execution')
        if index==0:
            _require_review(len(ids)==criterion['expected_new_loader_cases'],
                'loader newly collected unit case count differs from its frozen declaration')
        all_ids.extend(ids);actual_junit.extend(actual)
        group_proofs.append(dict(test_file=name,collected_nodeids=collect_row['collected_nodeids'],
            run_inventory=run_row['run_inventory'],junit=xml_ref,cases=len(ids),
            collection=collect_iso,execution=run_iso,source_manifest=default_ref))
    _require_review(len(all_ids)==len(set(all_ids))==collected.get('total_cases')==summary['expected_total_cases']
        and len(actual_junit)==len(set(actual_junit))==summary['total_cases'],
        'loader complete exact collection/execution coverage differs')

    probe=summary.get('real_import_probe',{});probe_output=root/'real_import_probe'
    probe_iso=isolated(probe,probe_output,active_ref,[str(LOADER_REAL_PROBE)])
    result_ref=reference(probe_output/'results.json')
    result=load_inside(probe.get('result'),probe_output/'results.json')
    _require_review(result.get('passed') is True and result.get('binding')==binding
        and result.get('cases')==[dict(domain=d,provider_calls=1,unchanged_constructed_sample=True)
            for d in ('physical','wire')]
        and result.get('provider_rejection_preserved') is True and result.get('actual_candidate_sources') is True
        and all(result.get(k)==0 for k in ('physical_steps','typed_submissions'))
        and all(result.get(k) is False for k in ('live_provider_authority_claimed','hardware_connected','complete_task_passed'))
        and result.get('helper')==reference(LOADER_REAL_PROBE),
        'actual import/helper probe did not preserve its explicitly constructed/no-motion scope')
    processes,rows=verify_candidate_process_imports(probe_output,binding,require_calls=True)
    _require_review(len(processes)==1 and len(rows)==3
        and processes[0]['import_receipt']==result.get('import_receipt')
        and processes[0]['calls']==3 and processes[0]['successful_calls']==2 and processes[0]['rejected_calls']==1
        and [r['record']['reference_domain'] for r in rows]==['physical','wire','wire']
        and [r['record']['accepted'] for r in rows]==[True,True,False]
        and rows[2]['record'].get('exception_type')=='ValueError'
        and rows[2]['record'].get('reason')=='declared injected provider rejection'
        and result.get('audit_status')==json.loads(checked_path(processes[0]['summary']).read_bytes()),
        'real import probe did not actually record both domains and the same third-call rejection')
    mixin=binding['actual_module_sources']['alicia_flexible_grasp.robot.contact_linear_compensation']
    _require_review(result.get('gateway_import')==dict(
        handler_module='alicia_flexible_grasp.robot.contact_linear_compensation',
        handler_code_filename=mixin['path'],source=mixin,helper_is_observed_production_function=True),
        'actual import probe inherited a different handler/helper')
    return dict(summary=summary_ref,criteria=criterion_ref,active_manifest=active_ref,
        defaultoff_manifest=default_ref,collected=collected_ref,total_cases=len(all_ids),
        new_loader_cases=group_proofs[0]['cases'],retained_consumer_cases=sum(p['cases'] for p in group_proofs[1:]),
        defaultoff_changes_only_explicit_selection=True,groups=group_proofs,
        actual_import_probe=dict(result=result_ref,isolation=probe_iso,processes=processes,calls=rows),
        unit_or_constructed_probe_is_not_world_success=True)


def verify_timed_pause_request():
    ref=reference(TIMED_PAUSE_REQUEST)
    _require_review(ref['sha256']==TIMED_PAUSE_SHA256,
        'new user timed-pause request bytes differ from the actual1405 receipt')
    request=json.loads(checked_path(ref).read_bytes())
    deadline=datetime.datetime.fromisoformat(USER_PAUSE_DEADLINE.replace('Z','+00:00'))
    requested=datetime.datetime.fromisoformat(request['requested_utc'].replace('Z','+00:00'))
    _require_review(request.get('schema')==1 and request.get('duration_sec')==18000
        and request.get('deadline_utc')==USER_PAUSE_DEADLINE
        and request.get('deadline_epoch_sec')==deadline.timestamp()
        and (deadline-requested).total_seconds()==18000
        and request.get('campaign')==str(C)
        and request.get('registry_path')==str(TIMED_PAUSE_REQUEST.parent/'owned_registry.json')
        and request.get('automatic_resume') is False,
        'actual new five-hour pause request/deadline/scope contract differs')
    return dict(reference=ref,deadline_utc=USER_PAUSE_DEADLINE,automatic_resume=False)
