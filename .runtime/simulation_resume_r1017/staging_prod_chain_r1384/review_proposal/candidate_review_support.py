"""Support source embedded in review1395; preparation has no experiment effects."""

def _require_review(ok, reason):
    if not ok:
        raise ValueError(reason)


def production_candidate_binding():
    manifest=json.loads(checked_path(reference(MANIFEST)).read_bytes())
    ref=manifest.get('production_candidate_record')
    _require_review(isinstance(ref,dict) and set(ref)=={'path','sha256'},'production candidate manifest reference missing')
    path=checked_path(ref)
    _require_review(path.parent==LOADER_PLAN.parent,'production candidate record escapes the frozen source plan')
    record=json.loads(path.read_bytes())
    keys={'schema','kind','policy','candidate_root','modules','original_sources','patch',
          'targeted_checks','hardware_connected','production_applied'}
    _require_review(set(record)==keys and type(record['schema']) is int and record['schema']==1
        and record['kind']=='isolated_production_module_candidate'
        and record['policy']=='mapped_contact_geometry_baseline_v1'
        and record['hardware_connected'] is False and record['production_applied'] is False,
        'production candidate record schema/scope differs')
    root=W/'.runtime/simulation_resume_r1017/production_repair_candidate_r1382'
    _require_review(record['candidate_root']==str(root),'production candidate root differs')
    robot=root/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot'
    package='alicia_flexible_grasp.robot'
    modules={package+'.'+name:reference(robot/(name+'.py')) for name in
             ('contact_geometry_baseline','contact_linear_compensation')}
    original=reference(W/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/contact_linear_compensation.py')
    loader=reference(W/'simulation_validation/production_candidate_loader.py')
    _require_review(record['modules']==modules and record['original_sources']=={original['path']:original['sha256']}
        and record['patch']==reference(root/'production_candidate.patch')
        and record['targeted_checks']==reference(C/'production_candidate_checks_r1383/results.json'),
        'candidate actual modules, retained original, patch or targeted checks differ')
    for bound in [ref,loader,original,*modules.values()]:
        _require_review(manifest['canonical_source_sha256'].get(bound['path'])==bound['sha256'],
            'candidate source/record was not frozen: '+bound['path'])
    checks=json.loads(checked_path(record['targeted_checks']).read_bytes())
    _require_review(checks.get('all_passed') is True and checks.get('exact_collected_test_coverage') is True
        and checks.get('total_collected')==checks.get('total_executed')==441
        and all(checks.get(k)==0 for k in ('total_failures','total_errors','total_skipped'))
        and checks.get('candidate_patch_applied') is False and checks.get('production_deployed') is False,
        'retained441 production candidate source-bound tests incomplete')
    criterion=json.loads(checked_path(checks['criteria']).read_bytes())
    _require_review(criterion.get('candidate_patch')==record['patch']
        and all(criterion.get('candidate_sources',{}).get(v['path'])==v['sha256'] for v in modules.values()),
        'retained441 tested different candidate bytes')
    test_runs=[r for r in checks.get('records',[]) if r.get('stage')=='run']
    expected_modules={k.rsplit('.',1)[1]:v for k,v in modules.items()}
    _require_review(len(test_runs)==9 and all(r.get('complete') is True
        and r.get('isolation',{}).get('passed') is True and r.get('modules')==expected_modules for r in test_runs),
        'retained441 did not actually load both candidate modules in all nine groups')
    binding=dict(policy=record['policy'],record=ref,actual_module_sources=modules,
        retained_original_mixin=original,loader_source=loader)
    return manifest,ref,record,binding


def _candidate_function_source_sha(path):
    text=Path(path).read_text();tree=ast.parse(text)
    funcs=[n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='geometry_baseline']
    _require_review(len(funcs)==1,'candidate baseline function is not unique')
    n=funcs[0]
    return hashlib.sha256(''.join(text.splitlines(True)[n.lineno-1:n.end_lineno]).encode()).hexdigest()


def verify_candidate_process_imports(root, expected_binding, snapshot_reader=None, require_calls=False):
    """Validate complete, actual per-PID imports/calls without creating old audits."""
    root=Path(root)
    imports=sorted(root.rglob('production_candidate_calls/*/import.json'))
    _require_review(0<len(imports)<=32,'actual candidate per-process import receipts missing or unbounded')
    package='alicia_flexible_grasp.robot'
    helper=expected_binding['actual_module_sources'][package+'.contact_geometry_baseline']
    expected_function_sha=_candidate_function_source_sha(helper['path'])
    all_rows=[];processes=[]
    def read_path(path):
        path=Path(path)
        _require_review(root in path.parents and path.resolve(strict=True)==path,
            'candidate process evidence escapes canonical task/qualification output')
        if snapshot_reader is not None:
            return snapshot_reader(str(path.relative_to(P)),required=True)
        return json.loads(checked_path(reference(path)).read_bytes())
    for path in imports:
        imp=read_path(path);directory=path.parent;pid=imp.get('pid')
        _require_review(positive_int(pid) and directory.name==str(pid)
            and imp.get('schema')==1 and imp.get('kind')=='actual_production_candidate_import'
            and all(imp.get(k)==v for k,v in expected_binding.items())
            and imp.get('original_function_code_filename')==helper['path']
            and imp.get('original_function_source_sha256')==expected_function_sha
            and imp.get('actual_helper_module')==package+'.contact_geometry_baseline'
            and imp.get('maximum_call_records')==128 and imp.get('import_is_not_execution_proof') is True
            and imp.get('observer_modifies_arguments') is False,
            'actual candidate process import binding/source identity differs')
        summary=read_path(directory/'summary.json')
        count=summary.get('calls_seen')
        _require_review(type(count) is int and 0<=count<=128
            and summary.get('schema')==1 and summary.get('kind')=='transparent_production_candidate_call_summary'
            and summary.get('pid')==pid and summary.get('record')==expected_binding['record']
            and summary.get('import_receipt')==reference(path)
            and summary.get('recorded_calls')==count and summary.get('completed_calls')==count
            and type(summary.get('successful_calls')) is int and type(summary.get('rejected_calls')) is int
            and summary['successful_calls']+summary['rejected_calls']==count
            and summary.get('maximum_call_records')==128 and summary.get('overflow') is False
            and summary.get('audit_errors')==[] and summary.get('audit_error') is False
            and summary.get('complete') is True and summary.get('inflight_calls')==0,
            'candidate observation summary incomplete, failed or overflowed')
        files=sorted(directory.glob('call_*.json'))
        _require_review([f.name for f in files]==['call_%06d.json'%n for n in range(1,count+1)],
            'candidate call records absent, duplicated or noncontiguous')
        rows=[]
        for number,file in enumerate(files,1):
            row=read_path(file)
            _require_review(row.get('schema')==1 and row.get('kind')=='transparent_production_candidate_call'
                and row.get('pid')==pid and row.get('call_sequence')==number
                and positive_int(row.get('thread_id')) and row.get('record')==expected_binding['record']
                and row.get('observer_source')==expected_binding['loader_source']
                and row.get('callee_source')==helper
                and row.get('original_function_code_filename')==helper['path']
                and row.get('original_invocations')==1 and row.get('observer_modified_arguments') is False
                and all(row.get(k) is False for k in ('trajectory_modified','sample_modified','source_timestamps_changed'))
                and not any(k in row for k in ('before_snapshot_error','after_snapshot_error','hold_snapshot_error')),
                'candidate call did not preserve real callee/arguments/input bytes')
            _require_review(type(row.get('accepted')) is bool,'candidate accepted verdict is not explicit')
            if row['accepted']:
                _require_review(row.get('returned_value_is_original_result') is True
                    and row.get('same_exception_rethrown') is False,
                    'accepted helper did not preserve its original return object')
            else:
                _require_review(row.get('returned_value_is_original_result') is False
                    and row.get('same_exception_rethrown') is True
                    and isinstance(row.get('exception_type'),str) and row['exception_type']
                    and isinstance(row.get('exception_module'),str) and isinstance(row.get('reason'),str),
                    'helper rejection did not preserve the original exception')
            snapshot_keys=('reference_domain','trajectory_sha256','sample_sha256','source_bias_sha256','binding_id',
                'epoch_ns','context_epoch_ns','live_control_epoch_ns','joint_names','first_waypoint_positions',
                'first_waypoint_velocities','first_waypoint_accelerations','frozen_source_start',
                'original_start_tolerance_rad','provider','source_stamps')
            _require_review(isinstance(row.get('after'),dict)
                and all(row.get(k)==row['after'].get(k) for k in snapshot_keys),
                'candidate before/after app-input snapshot differs')
            rows.append(dict(pid=pid,index=number,path=str(file),reference=reference(file),record=row))
        _require_review(sum(r['record']['accepted'] for r in rows)==summary['successful_calls'],
            'candidate accepted/rejected counts differ from call rows')
        processes.append(dict(pid=pid,import_receipt=reference(path),summary=reference(directory/'summary.json'),
            calls=count,successful_calls=summary['successful_calls'],rejected_calls=summary['rejected_calls']))
        all_rows.extend(rows)
    _require_review(not require_calls or all_rows,'actual candidate module imports did not execute any helper call')
    return processes,all_rows


def verify_actual_production_candidate(read,actual_config,graph,graph_configuration,launch):
    manifest,record_ref,record,binding=production_candidate_binding()
    runtime=json.loads(checked_path(reference(RUNTIME_PLAN)).read_bytes())
    render=json.loads(checked_path(reference(RENDER/'session.json')).read_bytes())
    command=read('command.json',required=True)
    round_configuration=read('round_00/configuration_criteria.json',required=True)
    for item in (launch,runtime,render):
        _require_review(item.get('production_candidate_record')==record_ref,
            'task/runtime/render did not bind the declared production candidate')
    for item in (actual_config,round_configuration,graph_configuration,graph.get('status',{})):
        _require_review(isinstance(item,dict) and item.get('contact_geometry_baseline_candidate') is False,
            'old geometry AST candidate remained enabled with ordinary production candidate')
    for argv in (launch.get('argv'),command.get('command')):
        _require_review(isinstance(argv,list) and '--contact-geometry-baseline-candidate' not in argv,
            'old baseline AST CLI candidate remained enabled')
    _require_review(not (G/'contact_geometry_baseline_candidate').exists(),
        'old AST baseline evidence exists in new production-only candidate task')
    gateway=read('production_graph/production_candidate_gateway_import.json',required=True)
    status=graph.get('status',{})
    _require_review(graph_configuration.get('production_candidate_binding')==binding
        and status.get('production_candidate_binding')==binding and gateway.get('binding')==binding
        and gateway.get('old_contact_geometry_baseline_candidate') is False
        and gateway.get('module_import_is_not_execution_proof') is True,
        'actual graph/gateway ordinary production module binding differs')
    imported=gateway['import_receipt'];import_path=checked_path(imported)
    _require_review(P in import_path.parents and graph_configuration.get('production_candidate_import')==imported
        and status.get('production_candidate_import')==imported,
        'graph/gateway disagree about their actual process import receipt')
    actual=gateway.get('actual_gateway',{})
    mixin=binding['actual_module_sources']['alicia_flexible_grasp.robot.contact_linear_compensation']
    _require_review(actual.get('handler_module')=='alicia_flexible_grasp.robot.contact_linear_compensation'
        and actual.get('handler_code_filename')==mixin['path'] and actual.get('source')==mixin
        and actual.get('helper_is_observed_production_function') is True,
        'actual gateway inherited another handler or baseline implementation')
    processes,rows=verify_candidate_process_imports(P,binding,read,require_calls=True)
    graph_process=[p for p in processes if p['import_receipt']==imported]
    _require_review(len(graph_process)==1,'actual graph process missing from candidate imports')
    graph_summary=json.loads(checked_path(graph_process[0]['summary']).read_bytes())
    _require_review(status.get('production_candidate_audit_status')==graph_summary,
        'final graph candidate summary disagrees with complete per-process calls')
    def vector(x):
        return isinstance(x,(list,tuple)) and len(x)==6 and all(type(v) in (int,float) and math.isfinite(v) for v in x)
    def sha(x):
        return isinstance(x,str) and len(x)==64 and all(c in '0123456789abcdef' for c in x)
    groups=collections.defaultdict(lambda:collections.defaultdict(list))
    for entry in rows:
        row=entry['record']
        if row['accepted'] is not True:
            continue
        hold=row.get('hold',{});domain=row.get('reference_domain')
        _require_review(domain in ('physical','wire')
            and row.get('joint_names')==['Joint%d'%j for j in range(1,7)]
            and positive_int(row.get('epoch_ns')) and row.get('context_epoch_ns')==row['epoch_ns']
            and row.get('live_control_epoch_ns')==row['epoch_ns'] and isinstance(row.get('binding_id'),str) and row['binding_id']
            and all(sha(row.get(k)) for k in ('trajectory_sha256','sample_sha256','source_bias_sha256'))
            and all(vector(hold.get(k)) for k in ('positions','velocities','accelerations'))
            and all(v==0 for k in ('velocities','accelerations') for v in hold[k])
            and vector(row.get('first_waypoint_positions')) and vector(row.get('frozen_source_start'))
            and row.get('original_start_tolerance_rad')==1e-9
            and row.get('provider')=='_observation_reference_for_domain'
            and all(abs(a-b)<=1e-9 for a,b in zip(hold['positions'],row['first_waypoint_positions']))
            and all(abs(a-b)<=1e-9 for a,b in zip(hold['positions'],row['frozen_source_start'])),
            'accepted actual production helper lacks original live hold/start/model/domain proof')
        key=(entry['pid'],row['binding_id'],row['epoch_ns'],row['source_bias_sha256'],row['sample_sha256'])
        groups[key][domain].append(entry)
    planned=[]
    for log in graph.get('logs',[]):
        args=log.get('args',[])
        if args and str(args[0]).startswith('Contact linear compensation planned:') and len(args)>1:
            planned.append(dict(source_ns=log.get('now_ns'),evidence=json.loads(args[1])))
    matched=[]
    for key,domains in groups.items():
        for physical in domains.get('physical',[]):
            for wire in domains.get('wire',[]):
                ph=physical['record'];wr=wire['record']
                for plan in planned:
                    evidence=plan['evidence'];following=evidence.get('following_reference',{})
                    if (following.get('domain')!='mapped_physical' or following.get('binding_id')!=key[1]
                            or following.get('source_bias_sha256')!=key[3]
                            or following.get('execution_authorized') is not False
                            or following.get('future_following_verified') is not False
                            or not positive_int(plan['source_ns']) or plan['source_ns']<key[2]
                            or evidence.get('compensated_trajectory_sha256')!=wr['trajectory_sha256']
                            or not all(vector(evidence.get(k)) for k in ('measured_start_positions_rad','command_start_positions_rad'))
                            or not vector(following.get('frozen_bias_rad'))):
                        continue
                    if (any(abs(a-b)>1e-9 for a,b in zip(evidence['measured_start_positions_rad'],ph['frozen_source_start']))
                            or any(abs(a-b)>1e-9 for a,b in zip(evidence['command_start_positions_rad'],wr['frozen_source_start']))
                            or any(abs((w-p)-b)>1e-12 for w,p,b in zip(wr['frozen_source_start'],ph['frozen_source_start'],following['frozen_bias_rad']))):
                        continue
                    matched.append(dict(pid=key[0],binding_id=key[1],epoch_ns=key[2],source_bias_sha256=key[3],
                        sample_sha256=key[4],physical_call=physical['reference'],wire_call=wire['reference'],
                        planned_source_ns=plan['source_ns'],following_evidence=following,
                        compensated_retimed_trajectory_sha256=wr['trajectory_sha256']))
    _require_review(matched,'no actual physical/wire production helper pair matches original mapped planning evidence')
    return dict(record=record_ref,binding=binding,gateway_import=reference(G/'production_candidate_gateway_import.json'),
        processes=processes,actual_calls=rows,matched_original_planning=matched,
        ordinary_production_modules_exercised=True,old_ast_candidate_enabled=False,
        observed_nonzero_retimed_firstpoint_derivatives=any(any(v!=0 for field in
            ('first_waypoint_velocities','first_waypoint_accelerations') for v in r['record'].get(field,[]))
            for r in rows if r['record']['accepted']),
        production_candidate_fixture_tests_are_not_world_success=True,
        counterfactual_full_original_task_reproduced=False,
        metadata_replaces_original_closed_plan_or_contacts=False)


def verify_fresh_production_qualification(read,actual_config,graph_config,parameter_path):
    manifest,record_ref,record,binding=production_candidate_binding()
    qroot=QUALIFICATION_ROOT
    review_ref=reference(qroot/'results.json');review=json.loads(checked_path(review_ref).read_bytes())
    qref=reference(qroot/'qualification/qualification.json');q=json.loads(checked_path(qref).read_bytes())
    seal_ref=reference(qroot/'qualification/accepted_phase_qualification.json');seal=json.loads(checked_path(seal_ref).read_bytes())
    qcriterion_ref=reference(qroot/'criteria.json')
    qcriterion=json.loads(checked_path(qcriterion_ref).read_bytes())
    loader_checks_ref=reference(LOADER_CHECKS)
    loader_check_evidence=verify_loader_checks(binding)
    _require_review(all(item.get('plan')==reference(LOADER_PLAN)
        and item.get('correction_plan')==reference(LOADER_CORRECTION_PLAN)
        and item.get('probe_correction_plan')==reference(LOADER_PROBE_CORRECTION_PLAN)
        and item.get('worker_fixture_correction_plan')==reference(WORKER_FIXTURE_CORRECTION_PLAN)
        and item.get('source_manifest')==reference(MANIFEST)
        and item.get('loader_checks')==loader_checks_ref
        and item.get('production_candidate_record')==record_ref for item in (review,qcriterion))
        and qcriterion.get('maximum_qualification_entries')==1
        and qcriterion.get('automatic_retry') is False and qcriterion.get('automatic_tuning') is False
        and qcriterion.get('user_resume')==reference(C/'resume_r1384/authorization.json'),
        'fresh candidate qualification did not bind its frozen source/checks/record/resume')
    iso=json.loads(checked_path(seal['isolation_result']).read_bytes())
    command=json.loads(checked_path(seal['command']).read_bytes())
    _require_review(review.get('accepted') is True and review.get('fresh_case_count')==7
        and review.get('historical_model_reference_count')==31 and review.get('all_38_fresh') is False
        and review.get('parameter_record')==reference(parameter_path)
        and review.get('source_manifest')==reference(MANIFEST)
        and review.get('qualification')==qref and review.get('accepted_qualification')==seal_ref
        and seal.get('kind')=='simulation_closure_phase_acceptance' and seal.get('qualification')==qref
        and iso.get('passed') is True and iso.get('returncode')==0
        and iso.get('source_manifest_sha256')==reference(MANIFEST)['sha256']
        and not iso.get('source_changed') and not iso.get('import_violations') and not iso.get('boundary_attempts')
        and command.get('manifest')==str(MANIFEST) and command.get('manifest_sha256')==reference(MANIFEST)['sha256']
        and q.get('qualified') is True and q.get('checks') and all(q['checks'].values())
        and [x.get('role') for x in q.get('cases',[])]==['positive','repeat','collision_negative','contact_negative']
        and [x.get('role') for x in q.get('protocol_negatives',[])]==['stale','future','source_invalid']
        and q['binding']['parameter_sha256']==reference(parameter_path)['sha256']
        and q['binding'].get('contact_reference_policy')=='source_following_contact_closure_v1',
        'fresh seven-case candidate qualification/source/accepted envelope differs')
    previous_ref=reference(C/'simulation_speed_requalification_r1194/qualification/qualification.json')
    baseline=json.loads(checked_path(reference(C/'runtime_review_r1349/results.json')).read_bytes())
    _require_review(baseline.get('speed_requalification',{}).get('qualification')==previous_ref,
        'retained43 inventory differs from the original sealed A baseline qualification')
    previous=json.loads(checked_path(previous_ref).read_bytes())
    old_criterion=json.loads(checked_path(reference(C/'simulation_speed_requalification_r1194/criteria.json')).read_bytes())
    _require_review(qcriterion.get('argv')==old_criterion.get('argv')
        and qcriterion.get('immutable_request_refs')==old_criterion.get('immutable_request_refs'),
        'new seven-case qualification changed the retained requests or numeric qualification arguments')
    for frozen_input in qcriterion['immutable_request_refs'].values():
        checked_path(frozen_input)
    retained=set(previous['binding']['sources'])
    newrefs=[record_ref,binding['loader_source'],*binding['actual_module_sources'].values()]
    additions={r['path']:r['sha256'] for r in newrefs}
    sources=q['binding']['sources']
    _require_review(review.get('actual_qualification_source_count')==len(sources)
        and review.get('actual_candidate_sources')==newrefs,
        'new qualification summary differs from actual bound sources')
    _require_review(len(retained)==43 and set(sources)==retained|set(additions),
        'fresh qualification source/input inventory differs from retained originals plus actual candidate roles')
    executable=[];external=[]
    for path,sha in sources.items():
        _require_review(reference(path)['sha256']==sha,'fresh candidate qualification source changed: '+path)
        if path in manifest['canonical_source_sha256']:
            _require_review(manifest['canonical_source_sha256'][path]==sha,
                'fresh qualification runtime source differs from current source manifest')
            executable.append(path)
        else:
            external.append(path)
    _require_review(all(sources.get(path)==sha for path,sha in additions.items()),
        'fresh qualification omitted actual candidate module/loader/record bytes')
    from simulation_validation.closure_phase import acceptance_envelope, qualification_checks, trace_identity
    accepted=acceptance_envelope(seal)
    _require_review(accepted==q,'new qualification envelope does not read back the same proof')
    reports=[];case_refs=[]
    for entry in q['cases']:
        report_path=checked_path(entry['result'])
        _require_review(qroot/'qualification'/entry['role'] in report_path.parents,
            'new qualification case report escapes its declared role')
        report=json.loads(report_path.read_bytes())
        report['return_wall_sec']=entry['return_wall_sec']
        identity=trace_identity(report)
        _require_review(identity==entry['physical_trace_sha256'],
            'new qualification real physical trace identity differs')
        report['physical_trace_sha256']=identity
        reports.append(report);case_refs.append(entry['result'])
    rechecked=qualification_checks(reports)
    _require_review(rechecked.get('qualified') is True
        and all(q.get(k)==v for k,v in rechecked.items()),
        'fresh qualification original physical/negative/repeat checks do not recompute')
    for entry in q['protocol_negatives']:
        protocol_path=checked_path(entry['result'])
        _require_review(qroot/'qualification'/entry['role'] in protocol_path.parents,
            'new protocol-negative report escapes its declared role')
        protocol=json.loads(protocol_path.read_bytes())
        _require_review(protocol.get('binding')==q['binding']
            and protocol.get('prediction_mj_step_calls')==0
            and protocol.get('response',{}).get('phase_ok') is False,
            'fresh invalid protocol request reached physics or returned a passing phase')
    qprocesses,qcalls=verify_candidate_process_imports(qroot/'qualification',binding,require_calls=False)
    boundary=read('production_graph/twin_boundary/configuration.json',required=True)
    closure=read('production_graph/closure_phase/configuration.json',required=True)
    evaluator=boundary['evaluator']
    _require_review(actual_config.get('closure_phase_qualification')==seal_ref
        and graph_config.get('closure_phase_qualification')==seal_ref
        and closure.get('qualification')==seal_ref and evaluator.get('phase_qualification')==seal_ref
        and evaluator.get('phase_qualified') is True and evaluator.get('binding')==q['binding']
        and evaluator.get('qualified_for_gate') is False and evaluator.get('hardware_connected') is False,
        'actual evaluator, graph and worker did not all use the newly sealed candidate qualification')
    return dict(review=review_ref,criteria=qcriterion_ref,loader_checks=loader_checks_ref,
        loader_check_evidence=loader_check_evidence,
        qualification=qref,accepted_qualification=seal_ref,
        fresh_case_count=7,retained_qualification_case_count=0,qualification_reexecuted=True,
        current_runtime_source_manifest=reference(MANIFEST),historical_model_reference_count=31,
        all_38_fresh=False,current_source_input_count=len(sources),retained_original_source_count=len(retained),
        actual_candidate_role_bindings=additions,verified_manifest_sources=sorted(executable),
        verified_external_inputs=sorted(external),actual_evaluator_binding=evaluator['binding'],
        actual_qualification_processes=qprocesses,qualification_helper_calls=len(qcalls),
        recomputed_original_case_checks=rechecked,physical_case_reports=case_refs,
        qualification_import_is_not_mapped_handler_execution=True,
        historical_model_controls_reexecuted=False,original_production_success_claimed=False)
