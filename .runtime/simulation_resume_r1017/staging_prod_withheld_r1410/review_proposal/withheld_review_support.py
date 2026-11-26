"""Additional pure-read withheld-B input/history and qualification reuse proof."""


def verify_withheld_history():
    old_ref=reference(C/'complete_batch_plan_r1344/criteria.json')
    old=json.loads(checked_path(old_ref).read_bytes())
    rows=[r for r in old['cases'] if r.get('case_id')=='B']
    _require_review(len(rows)==1,'one original predeclared withheld-B input required')
    original=rows[0]
    refs=dict(baseline_review=reference(C/'runtime_review_r1357/results.json'),
        paired_control_review=reference(C/'runtime_review_r1395/results.json'),
        retained_original_a_review=reference(C/'runtime_review_r1349/results.json'))
    documents={k:json.loads(checked_path(v).read_bytes()) for k,v in refs.items()}
    for key,case,source in [('baseline_review','B',COMPLETION_SOURCE),
            ('paired_control_review','A',MANIFEST),('retained_original_a_review','A',COMPLETION_SOURCE)]:
        doc=documents[key]
        _require_review(doc.get('case_id')==case and doc.get('source_manifest')==reference(source)
            and doc.get('cleanup_complete') is True and doc.get('review_error') is None
            and doc.get('simulation_phase_success') is True and len(doc.get('checks',{}))==29
            and all(v is True for v in doc['checks'].values()),
            'withheld history baseline/control is not its actual sealed source-bound29/29 result: '+key)
    manifest,record_ref,record,binding=production_candidate_binding()
    control=documents['paired_control_review']
    actual=control.get('production_candidate_mapped_baseline',{}).get('evidence',{})
    _require_review(actual.get('record')==record_ref and actual.get('binding')==binding
        and actual.get('ordinary_production_modules_exercised') is True
        and actual.get('old_ast_candidate_enabled') is False
        and actual.get('matched_original_planning'),
        'paired A control did not exercise this same ordinary production candidate')
    qref=reference(QUALIFICATION_ROOT/'qualification/qualification.json')
    q=json.loads(checked_path(qref).read_bytes())
    prior=control.get('speed_requalification',{})
    _require_review(prior.get('review')==reference(QUALIFICATION_ROOT/'results.json')
        and prior.get('qualification')==qref
        and prior.get('accepted_qualification')==reference(QUALIFICATION_ROOT/'qualification/accepted_phase_qualification.json')
        and prior.get('actual_evaluator_binding')==q['binding']
        and prior.get('current_source_input_count')==len(q['binding']['sources'])
        and prior.get('qualification_reexecuted') is True and prior.get('fresh_case_count')==7,
        'retained Q1400 was not the actual qualification used by the paired new A task')
    for path,sha in q['binding']['sources'].items():
        _require_review(reference(path)['sha256']==sha,
            'retained qualification source/input changed after paired A: '+path)
    for key in ('initial_scene','world_object','geometry_preflight'):
        checked_path(original[key])
    _require_review(original['initial_scene']==reference(C/'initial_pose_preflight_r1302/B/results.json')
        and original['geometry_preflight']==reference(C/'initial_pose_preflight_r1302/B/geometric_acceptance.json')
        and original['world_object']==reference(C/'rectangular_box_r873/box/world.json'),
        'original withheld-B frozen scene/world/geometry refs differ')
    return dict(**refs,original_case_plan=old_ref,original_b_case=original,
        common_production_candidate_record=record_ref,retained_qualification=qref,
        current_qualification_source_count=len(q['binding']['sources']),
        original_b_result_not_relabelled_as_new_candidate_success=True,
        paired_a_result_does_not_prove_new_b_success=True,source_or_qualification_reexecution_claimed=False)


def verify_retained_qualification_declaration(record,require_count=True):
    qref=reference(QUALIFICATION_ROOT/'qualification/qualification.json')
    seal_ref=reference(QUALIFICATION_ROOT/'qualification/accepted_phase_qualification.json')
    q=json.loads(checked_path(qref).read_bytes())
    _require_review(record.get('qualification_reexecuted') is False
        and record.get('qualification_sources_unchanged') is True
        and record.get('fresh_qualification_case_count')==0
        and record.get('retained_qualification_case_count')==7
        and record.get('qualification')==qref and record.get('phase_qualification')==seal_ref
        and record.get('production_candidate_requalification')==reference(QUALIFICATION_ROOT/'results.json')
        and (not require_count or record.get('actual_qualification_source_count')==len(q['binding']['sources'])),
        'this withheld run must declare unchanged retained Q1400 and zero fresh qualification cases')
    return dict(qualification=qref,accepted_qualification=seal_ref,qualification_reexecuted=False,
        fresh_case_count=0,retained_case_count=7,actual_source_input_count=len(q['binding']['sources']))


def verify_withheld_deadline_binding():
    ref=reference(C/'deadline_r1418/binding.json')
    binding=json.loads(checked_path(ref).read_bytes())
    pause=verify_timed_pause_request()
    helper=reference(W/'.runtime/simulation_resume_r1017/deadline_pause_r1418.py')
    _require_review(binding.get('schema')==1 and binding.get('original_request')==pause['reference']
        and binding.get('user_deadline_utc')==USER_PAUSE_DEADLINE
        and binding.get('deadline_extended') is False and binding.get('helper')==helper
        and binding.get('registry',{}).get('path')==str(C/'deadline_r1418/owned_registry.json')
        and binding.get('previous_timer')=='simulation-deadline-pause-r1405.timer',
        'withheld timer owner must retain the original actual deadline and exact B-scoped binding')
    return ref
