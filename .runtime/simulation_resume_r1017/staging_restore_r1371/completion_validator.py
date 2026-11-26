def completion_original_derivation():
    """Reconstruct, rather than import/execute, the two frozen callback edits."""
    original_ref=reference(W/'src/alicia_flexible_grasp_supervisor/scripts/motion_gateway_node.py')
    text=checked_path(original_ref).read_text();tree=ast.parse(text)
    matches=[n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name=='_record_completed_controller_reference']
    if len(matches)!=1:raise ValueError('exact original completion callback required')
    before=textwrap.dedent(''.join(inspect.getblock(text.splitlines(True)[matches[0].lineno-1:])))
    expected='46885b9e223e51eeaeae9a7e08142cdc43f907dcc6040e7a7112c24f106ea652'
    old_iter='for _ in range(251):';new_iter='for _ in _isolated_completion_polls(self, lease, started, deadline):'
    query='            states = lease.query()\n';guard='            _isolated_completion_check_deadline(self, lease, started, deadline)\n'
    if hashlib.sha256(before.encode()).hexdigest()!=expected or before.count(old_iter)!=1 or before.count(query)!=1:
        raise ValueError('original completion callback source SHA/anchors differ')
    after=before.replace(old_iter,new_iter).replace(query,query+guard)
    rolled=ast.parse(after);loops=[n for n in ast.walk(rolled) if isinstance(n,ast.For) and isinstance(n.iter,ast.Call)
        and isinstance(n.iter.func,ast.Name) and n.iter.func.id=='_isolated_completion_polls']
    if len(loops)!=1:raise ValueError('one exact completion source loop required')
    loop=loops[0]
    if (ast.dump(loop.body[0],include_attributes=False)!=ast.dump(ast.parse('states = lease.query()').body[0],include_attributes=False)
            or ast.dump(loop.body[1],include_attributes=False)!=ast.dump(ast.parse(guard.strip()).body[0],include_attributes=False)):
        raise ValueError('post-query deadline guard is not at the declared boundary')
    loop.iter=ast.parse('range(251)',mode='eval').body;del loop.body[1]
    normalized=ast.dump(rolled,include_attributes=False)
    if normalized!=ast.dump(ast.parse(before),include_attributes=False):raise ValueError('completion callback changed beyond two AST edits')
    proof=dict(ast_edits=2,all_other_ast_unchanged=True,original_numeric_deadlines_unchanged=True,
        query_and_states_unchanged=True,real_sleep_unchanged=True,post_loop_quiesce_unchanged=True,
        original_ast_sha256=hashlib.sha256(normalized.encode()).hexdigest())
    return original_ref,before,after,proof


def verify_completion_source_loop(read,actual_config,graph_config,graph,actions,sensor_epoch):
    plan_ref=reference(COMPLETION_PLAN);plan=json.loads(checked_path(plan_ref).read_bytes())
    checks=json.loads(checked_path(reference(COMPLETION_CHECKS)).read_bytes())
    check_proof=verify_completion_checks(checks,reference(MANIFEST),plan_ref)
    if (plan.get('previous_manifest')!=reference(ENDPOINT_SOURCE) or plan.get('default_enabled') is not False
            or plan.get('optional_flag')!='completion_source_poll_candidate'
            or plan.get('original_source_deadline_sec')!=.5 or plan.get('nonrenewed_real_resource_sec')!=30.
            or plan.get('exact_original_callback_ast_edits')!=2 or plan.get('maximum_complete_task_entries')!=3
            or plan.get('maximum_correction_repeat_entries')!=1 or plan.get('automatic_retry') is not False):
        raise ValueError('finite original-deadline completion plan differs')
    for field in ('all_original_per_step_checks_unchanged','all_original_stationary_terminal_pending_quiesce_checks_retained',
            'message_bytes_and_timestamps_unchanged','physical_model_and_speed_unchanged',
            'source_time_not_advanced_by_candidate','production_source_read_only'):
        if plan.get(field) is not True:raise ValueError('completion invariant absent: '+field)
    launch=json.loads((LAUNCH_ROOT/'criteria.json').read_bytes());runtime=json.loads(RUNTIME_PLAN.read_bytes())
    render=json.loads((RENDER/'session.json').read_bytes());command=read('command.json',required=True)
    round_config=read('round_00/configuration_criteria.json',required=True)
    for record in (launch,runtime,render):
        if (record.get('completion_source_poll_candidate') is not True
                or record.get('completion_source_poll_plan')!=plan_ref
                or record.get('completion_source_poll_checks')!=reference(COMPLETION_CHECKS)
                or record.get('retained_endpoint_source_manifest')!=reference(ENDPOINT_SOURCE)
                or record.get('source_manifest')!=reference(MANIFEST)):
            raise ValueError('completion runtime/source/prerequisite activation differs')
    for record in (actual_config,round_config,graph_config,graph.get('status',{})):
        if not isinstance(record,dict) or record.get('completion_source_poll_candidate') is not True:
            raise ValueError('actual owner or original graph completion candidate disabled')
    for argv in (launch.get('argv'),command.get('command')):option_once(argv,'--completion-source-poll-candidate')
    prefix='production_graph/completion_source_poll/'
    cfg=read(prefix+'configuration.json',required=True)
    if not isinstance(cfg,dict):raise ValueError('actual completion instance configuration missing')
    original_ref,before,after,proof=completion_original_derivation()
    adapter_ref=reference(W/'simulation_validation/completion_source_poll.py')
    patch=''.join(difflib.unified_diff(before.splitlines(True),after.splitlines(True),fromfile='original_completion',tofile='isolated_completion'))
    if (read(prefix+'isolated_record_completed_controller_reference.py',json_data=False,required=True)!=after.encode()
            or read(prefix+'completion_source_poll.patch',json_data=False,required=True)!=patch.encode()):
        raise ValueError('actual callback source or exact two-edit patch differs')
    policy='isolated_completion_original_source_deadline_v1'
    frozen=json.loads(MANIFEST.read_bytes())['canonical_source_sha256']
    if (cfg.get('schema')!=1 or cfg.get('policy')!=policy or cfg.get('enabled') is not True or cfg.get('default')!='off'
            or cfg.get('scope')!=dict(qualified_phase=True,virtual_execution=True,task_clock='physics')
            or cfg.get('original_source')!=original_ref
            or cfg.get('original_handler_sha256')!='46885b9e223e51eeaeae9a7e08142cdc43f907dcc6040e7a7112c24f106ea652'
            or cfg.get('candidate_source')!=reference(G/'completion_source_poll/isolated_record_completed_controller_reference.py')
            or cfg.get('adapter_source')!=adapter_ref or cfg.get('patch')!=reference(G/'completion_source_poll/completion_source_poll.patch')
            or cfg.get('proof')!=proof or cfg.get('real_wall_budget_sec')!=30.
            or cfg.get('original_numeric_half_second_limit')!=.5 or cfg.get('states_and_query_unchanged') is not True
            or any(cfg.get(k) is not False for k in ('source_time_advanced','stationary_synthesized','production_class_modified','hardware_connected','lift_tested'))
            or any(frozen.get(x['path'])!=x['sha256'] for x in (original_ref,adapter_ref))):
        raise ValueError('actual instance callback/source/two-edit configuration differs')
    raw=read('production_graph/virtual_execution/physical_reference/events.jsonl',json_data=False,required=True)
    if not isinstance(raw,bytes):raise ValueError('actual original physical-reference events missing')
    native=[json.loads(line) for line in raw.splitlines() if line]
    files=sorted((G/'completion_source_poll').glob('[0-9][0-9][0-9][0-9][0-9][0-9].json'))
    if not files or [p.stem for p in files]!=['%06d'%i for i in range(1,len(files)+1)]:
        raise ValueError('complete actual completion callback sequence required')
    terminal_actions=[a for a in actions if a.get('verified') is True]
    if not terminal_actions:raise ValueError('no verified actual terminal action')
    receipts=[];used_goals=[];skipped_no_lease=[]
    for file in files:
        row=read(str(file.relative_to(P)),required=True)
        if (not isinstance(row,dict) or row.get('schema')!=1 or row.get('policy')!=policy or row.get('callback_invoked') is not True
                or row.get('original_callback_routing_verified') is not True or row.get('outcome')!='original_callback_returned'
                or row.get('real_wall_budget_sec')!=30. or row.get('physical_steps_advanced_by_candidate')!=0
                or row.get('source_timestamps_changed') is not False or row.get('exception_type') is not None
                or type(row.get('real_wall_elapsed_sec')) not in (int,float)
                or not math.isfinite(row['real_wall_elapsed_sec']) or not 0<=row['real_wall_elapsed_sec']<30.):
            raise ValueError('actual callback failed, was not routed, or exhausted its host budget')
        scope=row.get('source_wait')
        if scope is None:
            skipped_no_lease.append(reference(file));continue
        if (not isinstance(scope,dict) or not isinstance(row.get('planner_routes'),list) or not row['planner_routes']
                or any(type(x)is not str or not x for x in row['planner_routes'])):
            raise ValueError('actual physical callback lacks source scope or bound planner route')
        start=scope['original_started'];deadline=scope['original_deadline'];local=scope['original_local_deadline'];outer=scope['original_outer_deadline']
        polls=scope['polls'];brackets=scope['source_clock_brackets']
        if (not all(type(x)in(int,float) and math.isfinite(x) for x in (start,deadline,local,outer))
                or deadline!=min(local,start+.5) or not start<deadline<=outer or not positive_int(polls)
                or scope.get('post_query_checks')!=polls or not isinstance(brackets,list) or len(brackets)!=2*polls+1
                or scope.get('mapping_tolerance_sec')!=1e-6 or scope.get('original_numeric_half_second_limit')!=.5
                or scope.get('original_deadlines_retained') is not True
                or any(scope.get(k) is not False for k in ('state_values_changed','source_time_advanced_by_candidate','lease_query_replaced','post_loop_quiesce_changed'))):
            raise ValueError('original completion source deadline/poll/query evidence differs')
        origin_ns=scope['mapping_origin_ns'];origin_clock=scope['mapping_origin_clock']
        if type(origin_ns)is not int or type(origin_clock)not in(int,float) or not math.isfinite(origin_clock):
            raise ValueError('actual completion clock mapping origin invalid')
        low=high=previous_ns=previous_clock=None
        for bracket in brackets:
            b=bracket['ros_before_ns'];m=bracket['monotonic'];a=bracket['ros_after_ns']
            if (type(b)is not int or type(a)is not int or not sensor_epoch<=b<=a
                    or type(m)not in(int,float) or not math.isfinite(m) or not start<=m<deadline
                    or (previous_ns is not None and (b<previous_ns or m<previous_clock))):
                raise ValueError('late/backwards/nonfinite actual completion bracket')
            lo=(m-origin_clock)-(a-origin_ns)/1e9;hi=(m-origin_clock)-(b-origin_ns)/1e9
            low=lo if low is None else max(low,lo);high=hi if high is None else min(high,hi)
            if low>high+1e-6 or any(type(bracket.get(k))not in(int,float) or not math.isfinite(bracket[k])
                    or not math.isclose(bracket[k],v,rel_tol=0.,abs_tol=1e-12)
                    for k,v in (('offset_low_sec',lo),('offset_high_sec',hi),('intersection_low_sec',low),('intersection_high_sec',high))):
                raise ValueError('actual completion source offset intersection differs')
            previous_ns=a;previous_clock=m
        first=brackets[0];last=brackets[-1]
        if (origin_ns!=first['ros_before_ns'] or origin_clock!=first['monotonic']
                or scope.get('first_source_ns')!=first['ros_before_ns'] or scope.get('last_source_ns')!=last['ros_after_ns']
                or scope.get('first_source_clock')!=first['monotonic'] or scope.get('last_source_clock')!=last['monotonic']
                or not math.isclose(scope['source_elapsed_sec'],last['monotonic']-start,rel_tol=0.,abs_tol=1e-12)
                or not math.isclose(scope['offset_intersection_low_sec'],low,rel_tol=0.,abs_tol=1e-12)
                or not math.isclose(scope['offset_intersection_high_sec'],high,rel_tol=0.,abs_tol=1e-12)):
            raise ValueError('callback actual source endpoint/offset summary differs')
        eligible=[a for a in terminal_actions if a['terminal']['source_ns']<=first['ros_before_ns']]
        if not eligible:raise ValueError('completion callback precedes measured successful terminal')
        action=max(eligible,key=lambda a:a['terminal']['source_ns']);goal=action['goal_id'];used_goals.append(goal)
        # The query returned before this final BEFORE read. Its AFTER bracket
        # may include another physics tick; do not borrow later truth from it.
        rows=[x for x in native if first['ros_before_ns']<=x.get('source_ns',0)<=last['ros_before_ns']]
        queries=[x for x in rows if x.get('event')=='original_reference_service' and x.get('operation')==0
            and x.get('caller')=='/motion_gateway' and x.get('service') in ('/alicia_d/physical_reference','/bessica_d_hw_interface/physical_reference')]
        if len(queries)<2*polls or any(x.get('success')is not True for x in queries):
            raise ValueError('actual original query receipts do not cover completion polls')
        states=[x for x in rows if x.get('event')=='original_reference_state' and x.get('goal_id')==goal
            and x.get('goal_status')==3 and x.get('goal_error')==0 and x.get('pending_complete') is True
            and x.get('stationary') is True and x.get('evidence_valid') is True and x.get('gated') is False]
        expected_owners={'/alicia_d_driver_node','/bessica_d_hw_interface'}
        if not expected_owners<={x.get('owner') for x in states}:
            raise ValueError('no actual original pending+stationary truth on both endpoints inside the source window')
        receipts.append(dict(record=reference(file),goal_id=goal,polls=polls,source_wait_sec=scope['source_elapsed_sec'],
            original_source_deadline=deadline,first_source_ns=first['ros_before_ns'],last_query_upper_source_ns=last['ros_before_ns'],
            last_bracket_after_source_ns=last['ros_after_ns'],original_query_records=len(queries),
            actual_dual_stationary_receipts=len(states),old251_limit_exceeded=polls>251))
    if not receipts or len(set(used_goals))!=len(used_goals) or terminal_actions[-1]['goal_id'] not in used_goals:
        raise ValueError('actual final descent completion source loop was not independently exercised')
    exceeded=any(x['old251_limit_exceeded'] for x in receipts)
    return dict(configuration=reference(G/'completion_source_poll/configuration.json'),plan=plan_ref,checks=reference(COMPLETION_CHECKS),
        check_proof=check_proof,source_transition=finger_source_lineage()['transitions'][3],
        original_callback_source=original_ref,adapter_source=adapter_ref,derived_source=cfg['candidate_source'],
        original_query_and_states_unchanged=True,callback_receipts=receipts,no_lease_callback_records=skipped_no_lease,
        old251_limit_exceeded_in_this_run=exceeded,counterfactual_old_count_limit_reproduced_by_this_run=exceeded,
        counterfactual_status='observed_actual_poll_count_over251' if exceeded else 'not_reproduced_in_this_run',
        original_numeric_deadline_retained=.5,post_query_no_late_true_verified=True,real_time_acceptance=False)
