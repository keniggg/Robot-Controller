"""Read-only support draft for the new review. Not a task or result generator.

Callers supply the existing review's reference/checked_path helpers. Frozen
loader-plan field names follow the previous exact source-plan convention.
"""
import json
from pathlib import Path


def production_source_transition(*, campaign, workspace, current_manifest,
                                 reference, checked_path, source_delta):
    """Verify only the declared source1341 -> source1387 transition."""
    before_path = campaign/'source_manifest_r1341.json'
    plan_path = LOADER_PLAN
    plan_ref = reference(plan_path)
    plan = json.loads(checked_path(plan_ref).read_bytes())
    before_ref = reference(before_path)
    current_ref = reference(current_manifest)
    if plan.get('previous_manifest') != before_ref or plan.get('source_manifest') != current_ref:
        raise ValueError('production loader source predecessor differs')
    changed = set(plan.get('changed_sources', []))
    added = set(plan.get('added_sources', []))
    expected_changed = {str(workspace/'simulation_validation'/name) for name in
                        ('production_sensor_graph.py', 'a_twin_evaluator.py')}
    if changed != expected_changed or not added or changed & added:
        raise ValueError('production loader exact changed/addition contract differs')
    loader = str(workspace/'simulation_validation/production_candidate_loader.py')
    if loader not in added:
        raise ValueError('production loader implementation missing from additions')
    archive = revision_archive_sources(current_manifest, reference=reference, checked_path=checked_path)
    transition = source_delta(before_path, current_manifest, changed=changed, added=added, archived=archive)
    old = json.loads(checked_path(before_ref).read_bytes())['canonical_source_sha256']
    new = json.loads(checked_path(current_ref).read_bytes())['canonical_source_sha256']
    archived = {}
    for path in changed:
        ref = reference(LOADER_PLAN.parent/'before'/Path(path).name)
        if ref['sha256'] != old[path]:
            raise ValueError('production loader original source archive differs: '+path)
        archived[path] = ref
    proposals = plan.get('proposed_files')
    extra = plan.get('additional_declared_sources')
    direct_added = {str(workspace/'simulation_validation'/name) for name in
        ('production_candidate_loader.py','test_production_candidate_loader.py')}
    direct = changed | direct_added
    if (not isinstance(proposals,list) or len(proposals)!=len(direct)
            or {x.get('target') for x in proposals}!=direct or not isinstance(extra,dict)
            or set(extra)!=(added-direct_added) or set(extra)&direct
            or set(extra)|direct!=changed|added
            or any(new.get(path)!=sha for path,sha in extra.items())):
        raise ValueError('production loader exact proposal/additional-source inventories differ')
    for item in proposals:
        path = item['target']
        if (item.get('previous_sha256') != old.get(path)
                or reference(checked_path(item['proposal']))['sha256'] != new.get(path)):
            raise ValueError('production loader proposal/source identity differs: '+path)
    return dict(transition=transition, source_plan=plan_ref, before_archives=archived,
                additional_declared_sources=extra,
                production_source_files_modified=False,
                active_candidate_record=json.loads(checked_path(current_ref).read_bytes()).get(
                    'production_candidate_record'))


def revision_archive_sources(manifest_path, *, reference, checked_path):
    """Find exact old bytes only in the explicitly declared correction archives."""
    target=json.loads(checked_path(reference(manifest_path)).read_bytes())['canonical_source_sha256']
    result={}
    for plan_path in [LOADER_PLAN,*[stage[0] for stage in SOURCE_CORRECTIONS]]:
        plan=json.loads(checked_path(reference(plan_path)).read_bytes())
        predecessor=json.loads(checked_path(plan['previous_manifest']).read_bytes())['canonical_source_sha256']
        for path in plan.get('changed_sources',[]):
            if target.get(path)!=predecessor.get(path):
                continue
            archive=plan_path.parent/'before'/Path(path).name
            old=reference(archive)
            if old['sha256']!=target[path]:
                raise ValueError('declared exact revision archive differs: '+path)
            result[path]=archive
    return result


def retained_newly_changed_source(*, source, manifest_ref, frozen, campaign,
                                 reference, checked_path):
    """Exact archive fallback; old1263/1281 still keep their own byte versions."""
    path=source['path'];expected=source['sha256']
    if frozen.get(path)!=expected or source.get('expected_sha256')!=expected:
        raise ValueError('retained import does not match its own manifest')
    archives=revision_archive_sources(checked_path(manifest_ref),reference=reference,checked_path=checked_path)
    if path not in archives:
        return None
    archived=reference(archives[path])
    if archived['sha256']!=expected:
        raise ValueError('new archive does not preserve retained executed bytes')
    return dict(original_path=path,source_manifest=manifest_ref,verified=archived,
        archived=True,current_source=reference(path),historical_test_reexecuted=False,
        archive_basis='exact predecessor SHA equals the historical execution own manifest SHA')


def production_fixture_correction_transition(stage, *, reference, checked_path, source_delta):
    """Each separately sealed fixture correction preserves its failed predecessor."""
    plan_path,before_path,after_path,changed_path=stage
    before_ref=reference(before_path);after_ref=reference(after_path)
    plan_ref=reference(plan_path);plan=json.loads(checked_path(plan_ref).read_bytes())
    changed=str(changed_path)
    if (plan.get('previous_manifest')!=before_ref
            or set(plan.get('changed_sources',[]))!={changed} or plan.get('added_sources')!=[]):
        raise ValueError('single fixture-only correction declaration differs: '+str(plan_path))
    before=json.loads(checked_path(before_ref).read_bytes())
    after=json.loads(checked_path(after_ref).read_bytes())
    old=before['canonical_source_sha256'];new=after['canonical_source_sha256']
    archive=reference(plan_path.parent/'before'/changed_path.name)
    if archive['sha256']!=old[changed]:
        raise ValueError('failed predecessor fixture bytes are not preserved exactly')
    proposal=plan.get('proposal')
    if (plan.get('schema')!=1 or plan.get('before')!=archive
            or plan.get('source_manifest')!=after_ref
            or plan.get('algorithm_sources_unchanged') is not True
            or plan.get('physical_parameters_unchanged') is not True
            or proposal!=reference(plan_path.parent/'proposal'/changed_path.name)
            or reference(checked_path(proposal))['sha256']!=new[changed]):
        raise ValueError('fixture-only correction exact before/proposal/scope differs from its new source')
    failed_ref=plan.get('failed_checks')
    failed=json.loads(checked_path(failed_ref).read_bytes())
    if (failed.get('all_passed') is not False or failed.get('source_manifest')!=before_ref
            or Path(failed_ref['path']).parent.parent!=C):
        raise ValueError('fixture correction failed predecessor was omitted or relabelled')
    archives=revision_archive_sources(after_path,reference=reference,checked_path=checked_path)
    transition=source_delta(before_path,after_path,changed={changed},added=set(),archived=archives)
    ignored={'canonical_source_sha256','retained_runtime_source_bindings'}
    if {k:v for k,v in before.items() if k not in ignored}!={
            k:v for k,v in after.items() if k not in ignored}:
        raise ValueError('fixture-only correction changed unrelated manifest policy/selection metadata')
    retained_key='retained_runtime_source_bindings'
    if (retained_key in before)!=(retained_key in after):
        raise ValueError('fixture-only correction added or removed retained source-binding metadata')
    retained_before=before.get(retained_key,{})
    retained_after=after.get(retained_key,{})
    if not isinstance(retained_before,dict) or not isinstance(retained_after,dict):
        raise ValueError('retained runtime source bindings must remain exact dictionaries')
    expected_retained=dict(retained_before)
    if changed in expected_retained:
        if expected_retained[changed]!=old[changed]:
            raise ValueError('retained original fixture binding differs from its own canonical old source')
        expected_retained[changed]=new[changed]
    if retained_after!=expected_retained:
        raise ValueError('retained source bindings changed beyond the same declared fixture path and new SHA')
    return dict(transition=transition,source_plan=plan_ref,before_fixture=archive,
        retained_runtime_source_binding_updated=changed in retained_before,
        failed_source_manifest_retained=before_ref,failed_checks_retained=failed_ref,
        failed_tests_relabelled_as_passed=False,
        production_candidate_or_runtime_code_changed=False)
