from pathlib import Path
import ast
B=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime/simulation_resume_r1017')
s=(B/'review_more_r1335.py').read_text()
s=s.replace("C/'complete_batch_plan_r1330/criteria.json'","C/'complete_batch_plan_r1344/criteria.json'")
s=s.replace("MANIFEST = C/'source_manifest_r1281.json'","MANIFEST = C/'source_manifest_r1341.json'")
s=s.replace('resume_r1300/authorization.json','resume_r1370/authorization.json')
s=s.replace("'A':(1331,1332,1333,1334,1335,1336)","'A':(1345,1346,1347,1348,1349,1350)")
s=s.replace("'B':(1311,1312,1313,1314,1315,1316)","'B':(1353,1354,1355,1356,1357,1358)")
s=s.replace("'C':(1319,1320,1321,1322,1323,1324)","'C':(1361,1362,1363,1364,1365,1366)")
s=s.replace('review_more_r1335.py','review_completion_r1349.py')
s=s.replace("'A':C/'runtime_review_r1296/results.json',\n        'B':C/'runtime_review_r1335/results.json','C':C/'runtime_review_r1315/results.json'","'A':C/'runtime_review_r1335/results.json',\n        'B':C/'runtime_review_r1349/results.json','C':C/'runtime_review_r1357/results.json'")
s=s.replace("baseline=json.loads(checked_path(reference(C/'runtime_review_r1335/results.json')).read_bytes())","baseline=json.loads(checked_path(reference(C/'runtime_review_r1349/results.json')).read_bytes())")
s=s.replace("len(baseline.get('checks',{}))!=28","len(baseline.get('checks',{}))!=29").replace('pass all28 before changed cases','pass all29 before changed cases')
anchor="    if case_id!='A':\n"
replacement="""    if case_id=='A':
        completion=json.loads(checked_path(reference(COMPLETION_PLAN)).read_bytes())
        old_result=previous.get('original_task_result')
        if (PREVIOUS_REVIEW_REF!=completion.get('previous_failed_task_review')
                or previous.get('simulation_phase_success') is not False
                or not isinstance(old_result,dict) or old_result.get('success') is not False
                or 'PHYSICAL_COMPLETION_' not in str(old_result.get('message',''))):
            raise ValueError('correction A must retain the actual failed stationary-provenance predecessor')
    if case_id!='A':
"""
assert s.count(anchor)==1;s=s.replace(anchor,replacement)
s=s.replace("geometry.get('base_source_manifest')!=reference(MANIFEST)","geometry.get('base_source_manifest')!=reference(ENDPOINT_SOURCE)")
s=s.replace("retained_sources=json.loads(MANIFEST.read_bytes())['canonical_source_sha256']","retained_sources=json.loads(ENDPOINT_SOURCE.read_bytes())['canonical_source_sha256']",1)
anchor="        geometry_proof=dict(result=geometry_ref,source=geometry_source,isolation=geometry_iso_ref,\n"
replacement="""        current_sources=json.loads(MANIFEST.read_bytes())['canonical_source_sha256']
        audits=sorted(checked_path(geometry_iso_ref).parent.glob('imports.*.json'))
        if not audits or len(audits)!=geometry_iso.get('imported_source_audits'):
            raise ValueError('retained geometry actual import audits missing')
        for audit_path in audits:
            audit=json.loads(audit_path.read_bytes())
            if audit.get('complete') is not True or audit.get('violations'):
                raise ValueError('retained geometry import audit incomplete')
            for source in audit.get('sources',[]):
                if source.get('category')=='project':
                    path=source['path'];sha=source['sha256']
                    if (sha!=source.get('expected_sha256') or reference(path)['sha256']!=sha
                            or geometry_manifest['canonical_source_sha256'].get(path)!=sha):
                        raise ValueError('retained geometry actual imported source changed')
                    if path!=geometry_source['path'] and current_sources.get(path)!=sha:
                        raise ValueError('retained geometry dependency differs from current correction source')
        geometry_proof=dict(result=geometry_ref,source=geometry_source,isolation=geometry_iso_ref,
"""
assert s.count(anchor)==1;s=s.replace(anchor,replacement)
s=s.replace("FINGER_SOURCE=C/'source_manifest_r1263.json'","FINGER_SOURCE=C/'source_manifest_r1263.json'\nENDPOINT_SOURCE=C/'source_manifest_r1281.json'\nCOMPLETION_PLAN=C/'completion_source_poll_plan_r1340/criteria.json'\nCOMPLETION_CHECKS=C/'completion_source_poll_checks_r1342/results.json'")
start=s.index('def finger_source_lineage():');end=s.index('\n\ndef option_once(',start)
fn=s[start:end]
fn=fn.replace('third=source_delta(FINGER_SOURCE,MANIFEST,changed=changed,added=added)',"old_archive={str(W/'simulation_validation'/n):C/'completion_source_poll_plan_r1340/before'/n for n in ('a_physics_run.py','a_physics_worker.py','production_sensor_graph.py')}\n    third=source_delta(FINGER_SOURCE,ENDPOINT_SOURCE,changed=changed,added=added,archived=old_archive)")
fn=fn.replace("new=json.loads(MANIFEST.read_bytes())['canonical_source_sha256']","new=json.loads(ENDPOINT_SOURCE.read_bytes())['canonical_source_sha256']")
fn=fn.replace("    return dict(transitions=[first,second,third]","""    new_changed={str(W/'simulation_validation'/n) for n in ('a_physics_run.py','a_physics_worker.py','production_sensor_graph.py')}
    new_added={str(W/'simulation_validation'/n) for n in ('completion_source_poll.py','test_completion_source_poll.py')}
    fourth=source_delta(ENDPOINT_SOURCE,MANIFEST,changed=new_changed,added=new_added)
    completion=json.loads(checked_path(reference(COMPLETION_PLAN)).read_bytes())
    current=json.loads(MANIFEST.read_bytes())['canonical_source_sha256']
    if (completion.get('previous_manifest')!=reference(ENDPOINT_SOURCE)
            or set(completion['changed_sources'])!=new_changed or set(completion['added_sources'])!=new_added):
        raise ValueError('completion correction exact source transition differs')
    for item in completion['proposed_files']:
        if (item.get('previous_sha256')!=new.get(item['target'])
                or reference(checked_path(item['proposal']))['sha256']!=current.get(item['target'])):
            raise ValueError('completion proposal source differs')
    return dict(transitions=[first,second,third,fourth]""")
s=s[:start]+fn+s[end:]
start=s.index('def retained_project_source(');end=s.index('\n\ndef verify_policy_check_cases(',start)
s=s[:start]+'''def retained_project_source(source,manifest,frozen):
    path=source['path'];expected=source['sha256']
    if expected!=source.get('expected_sha256') or frozen.get(path)!=expected:
        raise ValueError('historical imported project source differs from its own manifest')
    actual=reference(path)
    if actual['sha256']==expected:return dict(original_path=path,source_manifest=manifest,verified=actual,archived=False)
    finger_allowed={str(W/'simulation_validation'/n) for n in ('a_physics_run.py','a_physics_worker.py','production_sensor_graph.py','graph_process.py')}
    endpoint_allowed={str(W/'simulation_validation'/n) for n in ('a_physics_run.py','a_physics_worker.py','production_sensor_graph.py')}
    if manifest==reference(FINGER_SOURCE) and path in finger_allowed:
        archive=C/'endpoint_exit_plan_r1280/before'/Path(path).name
    elif manifest==reference(ENDPOINT_SOURCE) and path in endpoint_allowed:
        archive=C/'completion_source_poll_plan_r1340/before'/Path(path).name
    else:raise ValueError('historical source changed without an exact authorized archive: '+path)
    archived=reference(archive)
    if archived['sha256']!=expected:raise ValueError('archived historical source differs from manifest/import audit')
    return dict(original_path=path,source_manifest=manifest,verified=archived,archived=True,current_source=actual)
''' +s[end:]
anchor="        cases=list(__import__('xml.etree.ElementTree',fromlist=['parse']).parse(junit_path).getroot().iter('testcase'))\n"
start=s.index('def verify_endpoint_checks(');end=s.index('\n\ndef original_endpoint_status(',start)
fn=s[start:end]
assert fn.count(anchor)==1
fn=fn.replace(anchor,"""        historical_sources=json.loads(checked_path(manifest).read_bytes())['canonical_source_sha256']
        for audit in audits:
            for source in audit.get('sources',[]):
                if source.get('category')=='project':retained_project_source(source,manifest,historical_sources)
"""+anchor)
s=s[:start]+fn+s[end:]
s=s.replace("policy_runtime.get('required_total_chain_checks')!=28","policy_runtime.get('required_total_chain_checks')!=29")
s=s.replace('verify_endpoint_checks(exit_checks,manifest,exit_plan_ref)','verify_endpoint_checks(exit_checks,reference(ENDPOINT_SOURCE),exit_plan_ref)')
anchor="        required_missing = any(x['required'] for x in result['missing'])"
addition="""        completion_errors=[];completion_evidence={}
        try:
            completion_evidence=verify_completion_source_loop(read,actual_config,graph_config,graph,result['actions'],sensor_epoch)
        except (OSError,KeyError,TypeError,ValueError,AttributeError,ImportError,struct.error) as exc:
            completion_errors.append(type(exc).__name__+': '+str(exc))
        result['completion_source_deadline_loop']=dict(errors=completion_errors,evidence=completion_evidence)
        check('actual_completion_source_deadline_loop',not completion_errors,
            'actual completion source-deadline loop evidence incomplete: '+'; '.join(completion_errors))
"""
assert s.count(anchor)==1;s=s.replace(anchor,addition+anchor)
s=s.replace("expected_check_names=['actual_original_inactive_terminal_handoff'","expected_check_names=['actual_completion_source_deadline_loop','actual_original_inactive_terminal_handoff'")
s=s.replace('the required27retained+1terminal check set changed','the required28retained+1completion check set changed')
# Insert independently maintained new verifier before the original endpoint verifier.
extra=(B/'staging_restore_r1371/completion_checks.py').read_text()
marker='def original_endpoint_status('
s=s.replace(marker,extra+'\n\n'+marker,1)
validator=B/'staging_restore_r1371/completion_validator.py'
if validator.exists():s=s.replace(marker,validator.read_text()+'\n\n'+marker,1)
else:s=s.replace(marker,"def verify_completion_source_loop(*args,**kwargs):\n    raise ValueError('completion validator draft not yet restored')\n\n\n"+marker,1)
ast.parse(s)
q=B/'staging_restore_r1371/review_completion_r1349.py'
q.write_text(s)
print(q)
