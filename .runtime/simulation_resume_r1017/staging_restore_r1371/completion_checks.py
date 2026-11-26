def completion_original_derivative():
    original_ref=reference(W/'src/alicia_flexible_grasp_supervisor/scripts/motion_gateway_node.py')
    original_text=checked_path(original_ref).read_text();tree=ast.parse(original_text)
    method=next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name=='_record_completed_controller_reference')
    before=textwrap.dedent(''.join(inspect.getblock(original_text.splitlines(True)[method.lineno-1:])))
    if hashlib.sha256(before.encode()).hexdigest()!='46885b9e223e51eeaeae9a7e08142cdc43f907dcc6040e7a7112c24f106ea652':
        raise ValueError('original completion source/hash differs')
    old_iter='for _ in range(251):';new_iter='for _ in _isolated_completion_polls(self, lease, started, deadline):'
    query='            states = lease.query()\n';guard='            _isolated_completion_check_deadline(self, lease, started, deadline)\n'
    if before.count(old_iter)!=1 or before.count(query)!=1:raise ValueError('exact completion source anchors differ')
    after=before.replace(old_iter,new_iter).replace(query,query+guard)
    rolled=ast.parse(after);loops=[n for n in ast.walk(rolled) if isinstance(n,ast.For) and isinstance(n.iter,ast.Call)
        and isinstance(n.iter.func,ast.Name) and n.iter.func.id=='_isolated_completion_polls']
    if len(loops)!=1:raise ValueError('one completion iterable required')
    loop=loops[0]
    if (ast.dump(loop.body[0],include_attributes=False)!=ast.dump(ast.parse('states = lease.query()').body[0],include_attributes=False)
            or ast.dump(loop.body[1],include_attributes=False)!=ast.dump(ast.parse(guard.strip()).body[0],include_attributes=False)):
        raise ValueError('completion deadline guard placement changed')
    loop.iter=ast.parse('range(251)',mode='eval').body;del loop.body[1]
    normalized=ast.dump(rolled,include_attributes=False)
    if normalized!=ast.dump(ast.parse(before),include_attributes=False):raise ValueError('callback changed outside exact two edits')
    return original_ref,before,after,dict(ast_edits=2,all_other_ast_unchanged=True,original_numeric_deadlines_unchanged=True,
        query_and_states_unchanged=True,real_sleep_unchanged=True,post_loop_quiesce_unchanged=True,
        original_ast_sha256=hashlib.sha256(normalized.encode()).hexdigest())


def verify_completion_checks(summary,manifest,plan_ref):
    criterion_ref=reference(COMPLETION_CHECKS.parent/'criteria.json')
    criterion=json.loads(checked_path(criterion_ref).read_bytes())
    if (summary.get('all_passed') is not True or summary.get('source_manifest')!=manifest
            or summary.get('plan')!=plan_ref or summary.get('exact_collected_test_coverage') is not True
            or summary.get('total_cases')!=548 or summary.get('expected_total_cases')!=548
            or criterion.get('source_manifest')!=manifest or criterion.get('plan')!=plan_ref
            or criterion.get('previous_manifest')!=reference(ENDPOINT_SOURCE)):
        raise ValueError('current548 completion-source checks/source binding incomplete')
    nodeids=json.loads(checked_path(criterion['collected_nodeids']).read_bytes())
    mapping=json.loads(checked_path(criterion['collected_junit_ids']).read_bytes())
    old_criterion=json.loads((ENDPOINT_CHECKS.parent/'criteria.json').read_bytes())
    old_ids=set(json.loads(checked_path(old_criterion['collected_nodeids']).read_bytes()))
    added=set(nodeids)-old_ids
    if (len(nodeids)!=548 or len(set(nodeids))!=548 or set(mapping)!=set(nodeids)
            or len(set(mapping.values()))!=548 or len(old_ids)!=523 or not old_ids<set(nodeids) or len(added)!=25
            or any(n.split('::')[0]!='simulation_validation/test_completion_source_poll.py' for n in added)):
        raise ValueError('exact523 retained plus25 completion tests required')
    if (len(criterion.get('groups',[]))!=8
            or collections.Counter(n for g in criterion['groups'] for n in g)!=collections.Counter(nodeids)):
        raise ValueError('completion exact eight-group collection assignment differs')
    original_ref,before,after,proof=completion_original_derivative()
    generated_sha=hashlib.sha256(after.encode()).hexdigest()
    if generated_sha!='8c8b5d246bc51003c0ceefd8e1deeb61c31213ea967a5c7b3bf1aae7003aff33':
        raise ValueError('generated fixture exact two-edit callback SHA differs')
    rows=summary.get('rows');actual=[];groups=[];verified={};generated={}
    frozen=json.loads(checked_path(manifest).read_bytes())['canonical_source_sha256']
    if not isinstance(rows,list) or [r.get('group') for r in rows]!=list(range(8)):
        raise ValueError('eight source-bound completion test groups required')
    for row in rows:
        junit_path=checked_path(row['junit']);root=junit_path.parent
        iso_ref=reference(root/'isolation_result.json');iso=json.loads(checked_path(iso_ref).read_bytes())
        audits=[json.loads(p.read_bytes()) for p in root.glob('imports.*.json')]
        if (row.get('passed') is not True or row.get('exact_group_coverage') is not True or row.get('isolation')!=iso
                or iso.get('passed') is not True or iso.get('returncode')!=0
                or iso.get('source_manifest_sha256')!=manifest['sha256'] or iso.get('source_changed')
                or iso.get('import_violations') or iso.get('boundary_attempts') or not audits
                or len(audits)!=iso.get('imported_source_audits')
                or iso.get('sandbox',{}).get('private_namespace_verified') is not True
                or iso.get('seccomp',{}).get('installed') is not True
                or iso.get('seccomp',{}).get('network_syscalls_permitted') is not False):
            raise ValueError('completion group execution/isolation failed')
        for audit in audits:
            if audit.get('complete') is not True or audit.get('violations'):raise ValueError('completion import audit incomplete')
            for source in audit.get('sources',[]):
                path=source['path'];category=source.get('category')
                if category=='generated_fixture':
                    p=Path(path);base=root/'testdata'
                    if (row['group']!=0 or source.get('label')!='exec' or source.get('expected_sha256') is not None
                            or p.resolve(strict=True)!=p or not base in p.parents or p.parent.name!='candidate'
                            or p.name!='isolated_record_completed_controller_reference.py'
                            or source.get('sha256')!=generated_sha or reference(p)['sha256']!=generated_sha
                            or p.read_bytes()!=after.encode()):
                        raise ValueError('unbound fixture is not exact source-derived completion callback')
                    generated[path]=dict(source=reference(p),reconstructed_exact_two_edit_sha256=generated_sha,
                        original_callback_source=original_ref,category='generated_fixture',label='exec',expected_sha256=None)
                    continue
                if source.get('sha256')!=source.get('expected_sha256'):
                    raise ValueError('completion imported source SHA differs')
                if category=='project':
                    if path not in verified:verified[path]=reference(path)
                    if frozen.get(path)!=source['sha256'] or verified[path]['sha256']!=source['sha256']:
                        raise ValueError('current completion test source changed: '+path)
                elif category!='runner_bootstrap':
                    raise ValueError('unexpected completion import source category: '+str(category))
        cases=list(__import__('xml.etree.ElementTree',fromlist=['parse']).parse(junit_path).getroot().iter('testcase'))
        ids=[x.get('classname','')+'::'+x.get('name','') for x in cases]
        expected=[mapping[n] for n in criterion['groups'][row['group']]]
        if (not cases or any(any(c.tag in ('failure','error','skipped') for c in x) for x in cases)
                or collections.Counter(ids)!=collections.Counter(expected)
                or collections.Counter(ids)!=collections.Counter(row.get('test_ids',[]))):
            raise ValueError('completion JUnit coverage differs')
        actual.extend(ids);groups.append(dict(group=row['group'],junit=row['junit'],isolation=iso_ref,cases=len(ids)))
    if (len(actual)!=len(set(actual)) or collections.Counter(actual)!=collections.Counter(mapping.values())
            or len(generated)!=22):raise ValueError('current548 exact total or22 generated callback coverage differs')
    return dict(source_manifest=manifest,plan=plan_ref,total_cases=548,retained_case_ids=523,
        added_case_ids=25,groups=groups,verified_project_sources=list(verified.values()),generated_fixture_proofs=list(generated.values()))
