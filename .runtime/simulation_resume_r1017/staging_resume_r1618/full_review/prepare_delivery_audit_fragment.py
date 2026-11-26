# This fragment is inserted in the staged reviewer, never imported by a task.
PREPARE_PLAN = C/'prepare_delivery_plan_r1621/criteria.json'
PREPARE_PREDECESSOR = C/'source_manifest_r1592.json'
PREPARE_CHANGED = {str(W/'simulation_validation'/name) for name in (
    'a_physics_run.py','a_physics_worker.py','production_sensor_graph.py')}
PREPARE_ADDED = {str(W/'simulation_validation/prepare_delivery_candidate.py')}


def prepare_transition_exact():
    """Keep the old1592 snapshot and each exact replaced byte version."""
    proof=prepare_delivery_source_transition()
    if (proof['previous_source']!=reference(PREPARE_PREDECESSOR)
            or proof['source']!=reference(MANIFEST)
            or set(proof['archive'])!=PREPARE_CHANGED
            or {r['path'] for r in proof['changed']}!=PREPARE_CHANGED
            or {r['path'] for r in proof['added']}!=PREPARE_ADDED):
        raise ValueError('PREPARE source transition is not exactly three wiring files plus one candidate')
    before=json.loads(checked_path(proof['previous_source']).read_bytes())
    after=json.loads(checked_path(proof['source']).read_bytes())
    if ({k:v for k,v in before.items() if k!='canonical_source_sha256'}
            !={k:v for k,v in after.items() if k!='canonical_source_sha256'}):
        raise ValueError('PREPARE transition changed production or frozen selection records')
    for path,archive in proof['archive'].items():
        expected=W/'.runtime/simulation_resume_r1017/staging_resume_r1618/prepare_delivery_wiring/before'/Path(path).name
        if checked_path(archive)!=expected or archive['sha256']!=before['canonical_source_sha256'][path]:
            raise ValueError('PREPARE predecessor archive identity differs')
    return dict(proof,historical_tests_reexecuted=False,physical_steps=0)


def exact_prepare_original_derivative():
    """Rebuild the sole lexical wrapper without importing hardware/ROS code."""
    source=W/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/physical_reference_client.py'
    raw=source.read_text();tree=ast.parse(raw)
    classes=[n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='PhysicalReferenceLease']
    if len(classes)!=1:raise ValueError('original PhysicalReferenceLease class not unique')
    methods=[n for n in classes[0].body if isinstance(n,ast.FunctionDef) and n.name=='prepare']
    if len(methods)!=1 or methods[0].decorator_list:
        raise ValueError('original typed prepare callable shape differs')
    node=methods[0]
    original=''.join(raw.splitlines(True)[node.lineno-1:node.end_lineno])
    original_sha='c0a88b634e4a677abf0b8784ea837bc10e1d402d85019972b063a79d7972ac69'
    if hashlib.sha256(original.encode()).hexdigest()!=original_sha:
        raise ValueError('original prepare callable bytes differ from reviewed exact wrapper')
    original=textwrap.dedent(original)
    prefix=('    request = self._request(self.PREPARE)\n'
        '    driver = self._state(self._call(self.driver_call,deepcopy(request)),\n'
        '        (self.PREPARED,),baseline=True)\n')
    if original.count(prefix)!=1:raise ValueError('original first driver PREPARE block not unique')
    derived=original.replace(prefix,'    with _prepare_driver_guard(self):\n'+textwrap.indent(prefix,'    '))
    # Also establish the original enum values used in receipt validation.
    enum_assignments=[n for n in classes[0].body if isinstance(n,ast.Assign)
        and any(isinstance(t,ast.Tuple) and any(isinstance(x,ast.Name) and x.id=='LEGACY' for x in t.elts)
            for t in n.targets)]
    if (len(enum_assignments)!=1 or ast.dump(enum_assignments[0].value)
            !=ast.dump(ast.parse('range(8)',mode='eval').body)):
        raise ValueError('original phase enumeration shape differs')
    names=[x.id for x in enum_assignments[0].targets[0].elts]
    return source,original,derived,original_sha,names.index('LEGACY'),names.index('PREPARED')


def actual_prepare_delivery_evidence(read,actual_config,graph_config,graph):
    """Observe the candidate separately from the original32 task predicates."""
    transition=prepare_transition_exact();prerequisites=codec_prerequisites()
    records=[json.loads(checked_path(reference(path)).read_bytes()) for path in (
        MASTER_PATH,RUNTIME_PLAN,LAUNCH_ROOT/'criteria.json')]
    observed_ref=reference(C/'runtime_review_r1600/results.json')
    observed=json.loads(checked_path(observed_ref).read_bytes())
    if (observed.get('cleanup_complete') is not True or observed.get('review_error') is not None
            or observed.get('source_manifest')!=reference(PREPARE_PREDECESSOR)
            or observed.get('simulation_phase_success') is not False):
        raise ValueError('actual immediate failed1600 control must remain independently retained')
    for record in records:
        if (record.get('prepare_delivery_candidate') is not True
                or record.get('source_manifest')!=reference(MANIFEST)
                or record.get('selected_single_factor')!='prepare_delivery_candidate_only'
                or record.get('observed_control_review')!=observed_ref
                or record.get('continuation')!=reference(C/'continue_r1618/authorization.json')
                or record.get('standing_user_request_reference')!=record.get('continuation')
                or record.get('new_explicit_user_request_received') is not True):
            raise ValueError('PREPARE isolated single-factor/current authorization binding differs')
        for key in ('prepare_delivery_plan','prepare_delivery_checks','prepare_delivery_source_transition'):
            if record.get(key)!=prerequisites[key]:
                raise ValueError('PREPARE actual prerequisite differs: '+key)
    command=read('command.json',required=False)
    if not isinstance(command,dict):raise ValueError('actual PREPARE command missing')
    for argv in (records[-1].get('argv'),command.get('command')):
        option_once(argv,'--prepare-delivery-candidate')
    round_config=read('round_00/configuration_criteria.json',required=False)
    for config in (actual_config,round_config,graph_config,graph.get('status',{})):
        if not isinstance(config,dict) or config.get('prepare_delivery_candidate') is not True:
            raise ValueError('PREPARE actual owner/round/graph/status flag absent')
    directory=G/'prepare_delivery_candidate'
    configuration_ref=reference(directory/'configuration.json')
    cfg=json.loads(checked_path(configuration_ref).read_bytes())
    original_path,original,derived,original_sha,legacy,prepared=exact_prepare_original_derivative()
    module_ref=reference(W/'simulation_validation/prepare_delivery_candidate.py')
    frozen=json.loads(checked_path(reference(MANIFEST)).read_bytes())['canonical_source_sha256']
    original_ref=reference(original_path)
    if (cfg.get('schema')!=1 or cfg.get('policy')!='isolated_first_prepare_sdk_delivery_v1'
            or cfg.get('source')!=module_ref or cfg.get('original_source')!=original_ref
            or cfg.get('original_callable_sha256')!=original_sha
            or cfg.get('derivative')!=reference(directory/'derived_prepare.py')
            or cfg.get('source_wait_ns')!=100_000_000 or cfg.get('real_wall_wait_sec')!=2.
            or cfg.get('default')!='off'
            or any(cfg.get(k) is not False for k in ('original_deadlines_renewed',
                'original_driver_prepare_retried','physics_and_production_source_modified'))
            or any(frozen.get(ref['path'])!=ref['sha256'] for ref in (module_ref,original_ref))
            or (directory/'original_prepare.py').read_bytes()!=original.encode()
            or checked_path(cfg['derivative']).read_bytes()!=derived.encode()):
        raise ValueError('PREPARE actual sole original driver-call wrapper/source/configuration differs')
    runtime=json.loads(checked_path(reference(P/'production_graph_process/runtime.json')).read_bytes())
    pid=runtime.get('pid')
    if type(pid)is not int or pid<=0:raise ValueError('actual PREPARE graph PID invalid')
    audit_ref=reference(P/('imports.%d.json'%pid))
    audit=json.loads(checked_path(audit_ref).read_bytes())
    hits=[item for item in audit.get('sources',[]) if item.get('path')==module_ref['path']]
    if (audit.get('pid')!=pid or audit.get('complete') is not True or audit.get('violations')
            or len(hits)!=1 or hits[0].get('category')!='project'
            or hits[0].get('sha256')!=module_ref['sha256']
            or hits[0].get('expected_sha256')!=module_ref['sha256']):
        raise ValueError('PREPARE module was not actually imported by the bound graph process')
    native_ref=reference(G/'virtual_execution/physical_reference/events.jsonl')
    native=[json.loads(line) for line in checked_path(native_ref).read_bytes().splitlines() if line]
    files=sorted(directory.glob('[0-9][0-9][0-9][0-9][0-9][0-9].json'))
    if not files or [file.stem for file in files]!=['%06d'%i for i in range(1,len(files)+1)]:
        raise ValueError('PREPARE actual invocation records missing or non-contiguous')
    receipts=[];drained=[];already=[];fallback=[];failed=[]
    for file in files:
        ref=reference(file);row=json.loads(checked_path(ref).read_bytes())
        decision=row.get('decision');binding=row.get('binding_id')
        if (row.get('schema')!=1 or row.get('policy')!=cfg['policy']
                or not isinstance(binding,str) or not binding
                or not all(type(row.get(k))is int and row[k]>0 for k in ('issued_ns','deadline_ns','episode_deadline_ns'))
                or not row['issued_ns']<row['episode_deadline_ns']<=row['deadline_ns']
                or type(row.get('queries'))is not int or row['queries']<0
                or type(row.get('passed'))is not bool
                or type(row.get('wall_sec'))not in(int,float) or not math.isfinite(row['wall_sec']) or row['wall_sec']<0):
            raise ValueError('PREPARE actual invocation identity/deadline/report invalid')
        if row['passed'] is False:
            if not isinstance(row.get('failure'),str) or not row['failure']:
                raise ValueError('failed PREPARE invocation lost its original exception')
            failed.append(dict(record=ref,failure=row['failure'],decision=decision))
            receipts.append(dict(record=ref,binding_id=binding,passed=False,decision=decision))
            continue
        if row.get('failure') is not None or decision not in ('drained','already_delivered',
                'original_without_stationary_commit','original_without_delivery_lag_evidence'):
            raise ValueError('successful PREPARE invocation lacks a valid actual decision')
        state_owners={event.get('owner') for event in native
            if event.get('event')=='original_reference_state' and event.get('binding_id')==binding
            and event.get('phase')==prepared and event.get('gated') is True
            and event.get('pending_complete') is True and event.get('stationary') is True
            and event.get('evidence_valid') is True
            and row['issued_ns']<=event.get('source_ns',0)<min(row['deadline_ns'],row['episode_deadline_ns'])}
        if not {'/alicia_d_driver_node','/bessica_d_hw_interface'}<=state_owners:
            raise ValueError('successful PREPARE call lacks actual matching original dual PREPARED states')
        if decision in ('drained','already_delivered'):
            query=row.get('last_query')
            if (not isinstance(query,dict) or row['queries']<=0 or query.get('phase')!=legacy
                    or query.get('pending_complete') is not True or query.get('stationary') is not True
                    or not all(type(query.get(k))is int and query[k]>0 for k in (
                        'source_ns','sdk_stamp_ns','encoder_stamp_ns','controller_stamp_ns','commit_stamp_ns'))
                    or query['sdk_stamp_ns']!=query['commit_stamp_ns']
                    or not row['issued_ns']<=query['source_ns']<min(row['deadline_ns'],row['episode_deadline_ns'])
                    or any(not 0<=query['source_ns']-query[k]<=500_000_000
                        for k in ('sdk_stamp_ns','encoder_stamp_ns','controller_stamp_ns'))):
                raise ValueError('PREPARE actual delivery QUERY witness invalid')
            if decision=='drained':
                deadline=row.get('source_deadline_ns');start=row.get('wait_started')
                if (type(deadline)is not int or not query['source_ns']<deadline
                        or deadline>min(row['deadline_ns'],row['episode_deadline_ns'])
                        or not (isinstance(start,dict) or row.get('waited_for_inflight_write') is True)):
                    raise ValueError('PREPARE drain lacks bounded genuine wait witness')
                if start is not None:
                    if (start.get('pending_complete') is not False or start.get('phase')!=legacy
                            or type(start.get('source_ns'))is not int or type(start.get('sdk_stamp_ns'))is not int
                            or start.get('commit_stamp_ns')!=query['commit_stamp_ns']
                            or not 0<start['sdk_stamp_ns']<start['commit_stamp_ns']
                            or not row['issued_ns']<=start['source_ns']<=query['source_ns']
                            or not start['source_ns']<deadline<=start['source_ns']+100_000_000):
                        raise ValueError('PREPARE genuine delivery-lag start witness differs')
                drained.append(ref)
            else:
                if any(key in row for key in ('wait_started','source_deadline_ns','waited_for_inflight_write')):
                    raise ValueError('already-delivered decision includes an unreported drain')
                already.append(ref)
        else:
            fallback.append(ref)
        receipts.append(dict(record=ref,binding_id=binding,passed=True,decision=decision,
            original_prepared_state_owners=sorted(state_owners)))
    return dict(passed=not failed and bool(drained or already),configuration=configuration_ref,
        graph_pid=pid,actual_graph_import=audit_ref,native_original_events=native_ref,
        source_transition=transition,checks=prerequisites['prepare_delivery_checks'],
        receipts=receipts,drained=drained,already_delivered=already,original_fallback=fallback,failed=failed,
        actual_invocation_count=len(receipts),actual_delivery_guard_exercised=bool(drained or already),
        genuine_delivery_lag_repair_triggered=bool(drained),configured_only_is_not_acceptance=True,
        successful_original_prepare_corroborated_by_actual_dual_states=True,
        original_prepare_method_lexical_wrapper_verified=True,original_driver_prepare_retry_added=False,
        wait_wall_measurement_scope='report.wall_sec includes entire gateway prepare, not guard-only drain',
        drain_only_wall_elapsed_measured=False,scheduled_start_cap_enforced_by_verified_source=True,
        original_deadlines_extended=False,production_files_modified=False,physics_advanced_by_reviewer=0,
        real_time_performance_accepted=False,hardware_acceptance=False,
        historical_baseline_review=PREVIOUS_REVIEW_REF,immediate_failed_control_review=observed_ref)
