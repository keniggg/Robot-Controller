"""Offline negative/ownership contracts for the finite R27 runtime adapter."""
import ast
from copy import deepcopy
import importlib.util
import json
from pathlib import Path
import runpy
import sys
import types

import pytest


PATH = Path(__file__).resolve().parents[1]/'remote_only_revision_r3.py'
spec = importlib.util.spec_from_file_location('r27_remote_revision_r3_under_test', PATH)
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
selection_spec=importlib.util.spec_from_file_location('r27_original_selection',m.W/m.SELECTION)
selection=importlib.util.module_from_spec(selection_spec)
selection_spec.loader.exec_module(selection)


def sources():
    before = {p:h for p,h in m.BASELINE_PRODUCTION.items() if h is not None}
    before['src/retained_driver.cpp']='0'*64
    for p in m.BUSINESS_TESTS:
        if '/test_reachable_' in p:before[p]='a'*64
    after = dict(before, **{p:'1'*64 for p in m.BASELINE_PRODUCTION},
                 **{p:'2'*64 for p in m.BUSINESS_TESTS}, **{m.SELF:'3'*64,m.TEST:'4'*64})
    review = dict(kind='r27_offline_source_review',reviewed=True,
        baseline_release=dict(path='/frozen/r26.json',sha256=m.BASELINE_RELEASE_SHA),
        source_sha256=after,changed_sources=m.source_delta(before,after),
        additional_source_files=[m.SELF,m.TEST],additional_test_files=[m.TEST])
    return before,after,review


def nodes():
    before = {('/retained_%d'%i):dict(pid=100+i,parent_pid=90,start_ticks=str(900+i),
               cmdline_sha256='0'*64,uri='http://retained-%d/'%i) for i in range(16)}
    before[m.REMOTE] = dict(pid=200,parent_pid=90,start_ticks='1000',cmdline_sha256='1'*64,uri='http://old/')
    after = deepcopy(before)
    after[m.REMOTE] = dict(pid=300,parent_pid=80,start_ticks='2000',cmdline_sha256='2'*64,uri='http://new/')
    service = dict(ActiveState='active',SubState='running',MainPID='300',ControlGroup='/new.service')
    return before,after,service


def test_exact_five_production_and_ten_business_test_delta_is_accepted():
    before,after,review=sources()
    assert m.validate_source_delta(before,after,review)==m.source_delta(before,after)


@pytest.mark.parametrize('path',[
    'src/alicia_flexible_grasp_supervisor/scripts/motion_gateway_node.py',
    'src/real-arm/alicia_d_driver/src/alicia_d_driver_node.cpp',
    'src/alicia_grasp_modes/scripts/mode_aware_grasp_task.py',
    'src/alicia_grasp_modes/src/alicia_grasp_modes/runner_contract.py',
    'tools/full_stack_start.py', 'tools/run_recorded_manual_grasp.py',
    'src/alicia_grasp_modes/tests/test_silhouette_observation_planning.py',
])
def test_a_review_cannot_extend_the_production_or_test_delta(path):
    before,after,review=sources();after[path]='5'*64
    review['source_sha256']=after;review['changed_sources']=m.source_delta(before,after)
    with pytest.raises(RuntimeError,match='exceeds reviewed five-source'):
        m.validate_source_delta(before,after,review)


@pytest.mark.parametrize('path',sorted(set(m.BASELINE_PRODUCTION) | m.BUSINESS_TESTS))
def test_each_business_change_and_its_test_is_required(path):
    before,after,review=sources()
    if path in before:after[path]=before[path]
    else:after.pop(path)
    review['changed_sources']=m.source_delta(before,after)
    with pytest.raises(RuntimeError,match='must change together'):
        m.validate_source_delta(before,after,review)


@pytest.mark.parametrize('path',sorted(m.BASELINE_PRODUCTION))
def test_each_original_production_hash_is_pinned(path):
    before,after,review=sources();before[path]='f'*64
    review['changed_sources']=m.source_delta(before,after)
    with pytest.raises(RuntimeError,match='unexpected original'):
        m.validate_source_delta(before,after,review)


@pytest.mark.parametrize('path',sorted(m.ABANDONED))
def test_abandoned_compute_pair_adapter_cannot_be_added_to_review(path):
    before,after,review=sources();after[path]='5'*64
    review['additional_source_files'].append(path)
    review['changed_sources']=m.source_delta(before,after)
    with pytest.raises(RuntimeError,match='abandoned'):
        m.validate_source_delta(before,after,review)


def test_a_deleted_retained_source_cannot_be_hidden_in_a_finite_review():
    before,after,review=sources();after.pop('src/retained_driver.cpp')
    review['changed_sources']=m.source_delta(before,after)
    with pytest.raises(RuntimeError):m.validate_source_delta(before,after,review)


@pytest.mark.parametrize('path',[
    '/tmp/unreviewed.py', '../outside.py', '.runtime/r27_observation_planning_20261102/../outside.py',
    '.runtime/old_generation/tool.py', 'paper_innovation_validation_20261027/research.py',
])
def test_extra_deployment_source_cannot_escape_this_repair(path):
    before,after,review=sources();review['additional_source_files'].append(path)
    with pytest.raises(RuntimeError,match='escapes R27'):
        m.validate_source_delta(before,after,review)


@pytest.mark.parametrize('kind', ['unreviewed','wrong_baseline','wrong_hash','unfrozen_adapter','duplicate'])
def test_review_identity_and_each_helper_are_pinned(kind):
    before,after,review=sources()
    if kind=='unreviewed':review['reviewed']=False
    elif kind=='wrong_baseline':review['baseline_release']['sha256']='f'*64
    elif kind=='wrong_hash':review['changed_sources'][m.PRODUCTION]['after_sha256']='f'*64
    elif kind=='unfrozen_adapter':review['additional_source_files'].remove(m.SELF)
    else:review['additional_source_files'].append(m.TEST)
    with pytest.raises(RuntimeError):m.validate_source_delta(before,after,review)


def test_new_remote_with_independent_parent_and_unit_preserves_all_other_nodes():
    before,after,service=nodes()
    m.validate_transition(before,after,service,True)


@pytest.mark.parametrize('index',range(16))
@pytest.mark.parametrize('field',['pid','parent_pid','start_ticks','cmdline_sha256','uri'])
def test_any_retained_identity_change_rejects_the_transition(index,field):
    before,after,service=nodes()
    after['/retained_%d'%index][field] = 987 if field in ('pid','parent_pid') else 'changed'
    with pytest.raises(RuntimeError,match='preserved node identity changed'):
        m.validate_transition(before,after,service,True)


@pytest.mark.parametrize('change',['same_pid','same_ticks','same_parent','foreign_unit','inactive','outside_cgroup','missing','extra'])
def test_runtime_transition_rejects_duplicate_stale_or_foreign_ownership(change):
    before,after,service=nodes();membership=True
    if change=='same_pid':after[m.REMOTE]['pid']=before[m.REMOTE]['pid']
    elif change=='same_ticks':after[m.REMOTE]['start_ticks']=before[m.REMOTE]['start_ticks']
    elif change=='same_parent':after[m.REMOTE]['parent_pid']=before[m.REMOTE]['parent_pid']
    elif change=='foreign_unit':service['MainPID']='999'
    elif change=='inactive':service['ActiveState']='inactive'
    elif change=='outside_cgroup':membership=False
    elif change=='missing':after.pop('/retained_0')
    else:after['/uninvited']=deepcopy(after[m.REMOTE])
    with pytest.raises(RuntimeError):m.validate_transition(before,after,service,membership)


def test_evidence_bytes_are_checked_before_json_is_used(tmp_path):
    path=tmp_path/'evidence.json';path.write_text('{"passed": false}')
    frozen=m.ref(path);assert m.read_ref(frozen)==dict(passed=False)
    path.write_text('{"passed": true}')
    with pytest.raises(RuntimeError,match='bound evidence changed'):m.read_ref(frozen)


def test_live_command_line_rejects_unrecognized_actions_and_extra_flags():
    with pytest.raises(SystemExit):m.parser().parse_args(['cold-scan'])
    with pytest.raises(RuntimeError,match='unexpected CLI'):
        m.main(['child','--private','/not-read','--private-sha256','0'*64,'--prepare-lease'])


def test_import_is_offline_and_does_not_import_ros_or_production_modules():
    tree=ast.parse(PATH.read_text())
    top_imports={x.names[0].name.split('.')[0] for x in tree.body if isinstance(x,ast.Import)}
    top_imports|={x.module.split('.')[0] for x in tree.body if isinstance(x,ast.ImportFrom)}
    assert not top_imports.intersection({'rospy','rosgraph','alicia_d_driver','alicia_flexible_grasp','alicia_grasp_modes'})
    # A new adapter must never replace validation functions in the originals.
    assignments=[n for n in ast.walk(tree) if isinstance(n,(ast.Assign,ast.AnnAssign))]
    targets=[]
    for node in assignments:targets.extend(node.targets if isinstance(node,ast.Assign) else [node.target])
    forbidden={'cold_scan','validate_contract','source_check','node_snapshot','validate_state','observed_ready',
               'validate_automatic_entry_snapshot','attempt_lifecycle'}
    assert not any(isinstance(n,ast.Attribute) and n.attr in forbidden for n in targets)
    assert not any(isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute) and n.func.attr=='cold_scan'
                   for n in ast.walk(tree))


def test_manual_return_checks_retained_control_owners_without_requiring_remote_health():
    calls=[]
    ctx=object.__new__(m.AttemptContext)
    ctx.validate_contract=lambda manual_return=False:calls.append(('validate',manual_return))
    ctx.acceptance=dict(core_unit='core',core_service={'unit':'core'},master_identity={'pid':1},
        nodes={'/driver':{'pid':2},'/gui':{'pid':3},'/motion_gateway':{'pid':4}})
    ctx.stack=types.SimpleNamespace(properties=lambda _:dict(unit='core'),process=lambda _:dict(pid=1))
    ctx.idle=types.SimpleNamespace(OWNERS={'sdk':'/driver','manual':'/gui'})
    def node(master,name,caller):calls.append(('node',name));return ctx.acceptance['nodes'][name]
    def forbidden(*args):raise AssertionError('compute graph/health must not gate manual cleanup')
    ctx.rev=types.SimpleNamespace(node=node,graph=forbidden)
    ctx.health=types.SimpleNamespace(check_binding=forbidden,observe=forbidden)
    ctx.recorder=types.SimpleNamespace(check=forbidden,graph_owner=forbidden)
    ctx.recheck(types.SimpleNamespace(getPid=lambda:1),'test',manual_return=True)
    assert calls==[('validate',True),('node','/driver'),('node','/gui'),('node','/motion_gateway')]


def test_manual_return_still_rejects_changed_control_owner():
    ctx=object.__new__(m.AttemptContext)
    ctx.validate_contract=lambda **kw:None
    ctx.acceptance=dict(core_unit='core',core_service={},master_identity={'pid':1},
        nodes={'/driver':{'pid':2},'/motion_gateway':{'pid':4}})
    ctx.stack=types.SimpleNamespace(properties=lambda _:dict(),process=lambda _:dict(pid=1))
    ctx.idle=types.SimpleNamespace(OWNERS={'sdk':'/driver'})
    ctx.rev=types.SimpleNamespace(node=lambda *args:dict(pid=999))
    with pytest.raises(RuntimeError,match='manual-return owner changed'):
        ctx.recheck(types.SimpleNamespace(getPid=lambda:1),'test',manual_return=True)


@pytest.mark.parametrize('wire_stamp,reply_stamp',[
    ('1793673973096937656',1793673973096937656),
    (1793673973096937656,'1793673973096937656'),
    ('1793673973096937656','1793673973096937656'),
])
def test_reset_ack_uses_original_exact_nanosecond_selection_contract(wire_stamp,reply_stamp):
    frozen=dict(mode='unknown',strategy='observe_return',generation=2,stamp_ns=wire_stamp)
    ack=dict(frozen,stamp_ns=reply_stamp,ready=True)
    response=types.SimpleNamespace(success=True,message=json.dumps(ack))
    assert m.validate_reset_response(response,frozen,selection.parse_selection)==ack


@pytest.mark.parametrize('field,value',[
    ('stamp_ns',1793673973096937657),('stamp_ns',1793673973096937656.0),
    ('stamp_ns','1793673973096937656.0'),('generation',3),('generation',True),
    ('mode','carton'),('strategy','direct'),('ready',False),
])
def test_reset_ack_normalization_never_relaxes_any_selection_identity(field,value):
    frozen=dict(mode='unknown',strategy='observe_return',generation=2,stamp_ns='1793673973096937656')
    ack=dict(frozen,stamp_ns=1793673973096937656,ready=True);ack[field]=value
    with pytest.raises((RuntimeError,ValueError)):
        m.validate_reset_response(types.SimpleNamespace(success=True,message=json.dumps(ack)),frozen,selection.parse_selection)


def chain_fixture():
    output=Path('/verified/ssd/ros_log/session/remote_r27')
    revision=dict(path='/verified/revision.json',sha256='1'*64)
    release=dict(path='/verified/release.json',sha256='2'*64)
    contract=dict(path='/verified/original_contract.json',sha256='3'*64)
    review=dict(path='/verified/root_review.json',sha256='4'*64)
    reload_ref=dict(path=str(output/'reload_result.json'),sha256='5'*64)
    acceptance_ref=dict(path=str(output/'acceptance/result.json'),sha256='6'*64)
    before,after,service=nodes()
    common=dict(passed=True,revision=revision,execution_review=review,nodes=after,auxiliary_nodes={},
        remote_service=dict(unit='r27.service',properties=service),state=dict(epoch_ns=42),
        construction=dict(path=str(output/'construction.json'),sha256='9'*64),
        source_startup_receipt=dict(path=str(output/'source_start.json'),sha256='8'*64),
        remote_startup_binding=dict(path=str(output/'remote_startup_binding.json'),sha256='7'*64))
    deployed=dict(common,kind='r27_remote_only_reload_r3')
    accepted=deepcopy(dict(common,kind='r27_remote_only_acceptance_r3',typed_initial_contract_ready=True,
        reload=reload_ref,source_manifest=release,contract=contract))
    return [acceptance_ref,accepted,revision,output,release,contract,review,reload_ref,deployed]


def test_actual_typed_acceptance_and_reload_share_one_immutable_revision_chain():
    m.validate_acceptance_chain(*chain_fixture())


@pytest.mark.parametrize('case',[
    'foreign_acceptance_path','foreign_reload_path','old_full_acceptance','untyped','failed_acceptance',
    'failed_reload','foreign_reload_revision','different_reload_ref','different_release','different_contract',
    'different_review','different_remote','different_alias','different_unit','different_binding','different_epoch',
    'different_source_receipt','foreign_source_receipt_path','old_reload_kind','foreign_reload_review',
    'different_construction','foreign_construction_path',
])
def test_each_acceptance_reload_link_rejects_mismatch(case):
    args=chain_fixture();accepted,deployed=args[1],args[8]
    if case=='foreign_acceptance_path':args[0]['path']='/other/result.json'
    elif case=='foreign_reload_path':args[7]['path']='/other/reload_result.json'
    elif case=='old_full_acceptance':accepted['kind']='manual_full_stack_acceptance'
    elif case=='untyped':accepted['typed_initial_contract_ready']=False
    elif case=='failed_acceptance':accepted['passed']=False
    elif case=='failed_reload':deployed['passed']=False
    elif case=='foreign_reload_revision':deployed['revision']=dict(path='/other',sha256='0'*64)
    elif case=='different_reload_ref':accepted['reload']['sha256']='0'*64
    elif case=='different_release':accepted['source_manifest']['sha256']='0'*64
    elif case=='different_contract':accepted['contract']['sha256']='0'*64
    elif case=='different_review':accepted['execution_review']['sha256']='0'*64
    elif case=='different_remote':accepted['nodes'][m.REMOTE]['pid']=999
    elif case=='different_alias':accepted['auxiliary_nodes']['foreign']={}
    elif case=='different_unit':accepted['remote_service']['unit']='another.service'
    elif case=='different_binding':accepted['remote_startup_binding']['sha256']='0'*64
    elif case=='different_epoch':accepted['state']['epoch_ns']=43
    elif case=='different_source_receipt':accepted['source_startup_receipt']['sha256']='0'*64
    elif case=='foreign_source_receipt_path':deployed['source_startup_receipt']['path']='/other/source_start.json'
    elif case=='old_reload_kind':deployed['kind']='r27_remote_only_reload'
    elif case=='foreign_reload_review':deployed['execution_review']['sha256']='0'*64
    elif case=='different_construction':accepted['construction']['sha256']='0'*64
    elif case=='foreign_construction_path':deployed['construction']['path']='/other/construction.json'
    with pytest.raises(RuntimeError):m.validate_acceptance_chain(*args)


def alias_fixture():
    gateway=dict(pid=16013,parent_pid=15932,start_ticks='584538',cmdline_sha256='c'*64,
                 uri='http://gateway:45779/')
    aliases={'/move_group_commander_wrappers_1793674560303727341':
             dict(gateway,uri='http://gateway:40123/')}
    return gateway,aliases


@pytest.mark.parametrize('present',[False,True])
def test_initial_snapshot_can_capture_a_lazy_helper_in_the_unchanged_gateway(present):
    gateway,aliases=alias_fixture()
    if not present:aliases={}
    frozen=deepcopy(aliases)
    assert m.validate_gateway_aliases(aliases,gateway,None,capture=True)==frozen
    assert m.validate_gateway_aliases(aliases,gateway,frozen)==frozen


@pytest.mark.parametrize('field',['pid','parent_pid','start_ticks','cmdline_sha256'])
def test_initial_alias_capture_never_admits_a_foreign_process(field):
    gateway,aliases=alias_fixture()
    aliases[next(iter(aliases))][field]='foreign' if isinstance(gateway[field],str) else 999
    with pytest.raises(RuntimeError,match='foreign gateway alias'):
        m.validate_gateway_aliases(aliases,gateway,None,capture=True)


@pytest.mark.parametrize('fault',['wrong_name','two_aliases','removed','added','renamed','uri_changed',
                                'unfrozen','capture_overwrite'])
def test_frozen_alias_snapshot_rejects_membership_uri_changes_and_unbound_rechecks(fault):
    gateway,aliases=alias_fixture();frozen=deepcopy(aliases);name=next(iter(aliases));capture=False
    if fault=='wrong_name':aliases['/foreign']=aliases.pop(name)
    elif fault=='two_aliases':aliases['/move_group_commander_wrappers_2']=deepcopy(aliases[name])
    elif fault=='removed':aliases={}
    elif fault=='added':frozen={}
    elif fault=='renamed':aliases['/move_group_commander_wrappers_2']=aliases.pop(name)
    elif fault=='uri_changed':aliases[name]['uri']='http://gateway:another/'
    elif fault=='unfrozen':frozen=None
    elif fault=='capture_overwrite':capture=True
    with pytest.raises(RuntimeError):m.validate_gateway_aliases(aliases,gateway,frozen,capture=capture)


def alias_construction_fixture():
    gateway,aliases=alias_fixture();output=Path('/ssd/ros_log/session/r27')
    revision=dict(path='/review/revision.json',sha256='a'*64)
    reference=dict(path=str(output/'construction.json'),sha256='b'*64)
    construction=dict(kind='r27_remote_only_construction_r3',revision=deepcopy(revision),
        gateway_identity=deepcopy(gateway),baseline_auxiliary_nodes={},auxiliary_nodes=deepcopy(aliases))
    return [reference,construction,revision,output,{},gateway]


def test_current_alias_construction_preserves_the_empty_historical_acceptance():
    args=alias_construction_fixture();before=deepcopy(args[4])
    assert m.validate_alias_construction(*args)==args[1]['auxiliary_nodes']
    assert args[4]==before=={}


@pytest.mark.parametrize('change',['path','kind','revision','gateway','baseline','foreign_alias'])
def test_alias_snapshot_cannot_be_rebound_to_a_different_construction(change):
    args=alias_construction_fixture();reference,construction=args[:2]
    if change=='path':reference['path']='/other/construction.json'
    elif change=='kind':construction['kind']='unreviewed'
    elif change=='revision':construction['revision']['sha256']='0'*64
    elif change=='gateway':construction['gateway_identity']['start_ticks']='changed'
    elif change=='baseline':construction['baseline_auxiliary_nodes']={'unexpected':{}}
    elif change=='foreign_alias':construction['auxiliary_nodes'][next(iter(construction['auxiliary_nodes']))]['pid']=99
    with pytest.raises(RuntimeError):m.validate_alias_construction(*args)


@pytest.mark.parametrize('kwargs',[
    dict(remote={},expected_aliases=None,capture_aliases=True),
    dict(service={},expected_aliases=None,capture_aliases=True),
    dict(remote_absent=True,expected_aliases=None,capture_aliases=True),
    dict(expected_aliases={},capture_aliases=True),
])
def test_graph_cannot_capture_new_aliases_after_remote_transition_started(kwargs):
    revision=object.__new__(m.Revision)
    with pytest.raises(RuntimeError,match='only allowed with the original remote'):
        revision.graph(None,'caller',**kwargs)


def test_every_graph_call_requires_an_explicit_alias_snapshot_argument():
    with pytest.raises(TypeError,match='expected_aliases'):
        object.__new__(m.Revision).graph(None,'caller')


def source_receipt_fixture():
    _before,source_map,_review=sources()
    _old,new,_service=nodes();identity=new[m.REMOTE]
    revision=dict(path='/verified/revision.json',sha256='9'*64)
    relay=dict(path=str(m.W/m.RELAY),sha256='e'*64)
    receipt=dict(kind='r27_remote_source_start_r3',revision=revision,pid=identity['pid'],process=deepcopy(identity),
        entry=dict(path=str(m.W/m.SELF),sha256=source_map[m.SELF]),relay=relay,
        mode_entry=dict(path=str(m.W/m.MODE_ENTRY),sha256=source_map[m.MODE_ENTRY]),
        module_sources=m.expected_module_sources(source_map),dependency_bindings=m.expected_entry_bindings(),
        source_checked_before_original_main=True,original_entry_observed_at_main_guard=True,
        original_compiled_codes_match_frozen_sources=True,temporary_entry_trace_removed_before_main=True,
        actual_compiled_code_sha256=dict(relay='1'*64,mode_entry='2'*64),
        memory_attestation=False)
    return [receipt,deepcopy(revision),identity,source_map,deepcopy(relay)]


def test_source_receipt_binds_actual_entry_four_dependencies_and_remote_instance():
    m.validate_source_receipt(*source_receipt_fixture())


@pytest.mark.parametrize('field',[
    'kind','revision','pid','process','entry','relay','mode_entry','module_sources','dependency_bindings',
    'source_checked_before_original_main','original_entry_observed_at_main_guard',
    'original_compiled_codes_match_frozen_sources','temporary_entry_trace_removed_before_main','memory_attestation',
    'actual_compiled_code_sha256',
])
def test_any_missing_or_foreign_source_receipt_field_rejects(field):
    args=source_receipt_fixture();receipt=args[0]
    if field in ('pid',):receipt[field]=999
    elif field=='kind':receipt[field]='old_planner_preload'
    elif field=='process':receipt[field]['start_ticks']='9999'
    elif field in ('entry','relay','mode_entry','revision'):receipt[field]['sha256']='0'*64
    elif field in ('module_sources','dependency_bindings','actual_compiled_code_sha256'):receipt[field]={}
    else:receipt[field]=not receipt[field]
    with pytest.raises(RuntimeError):m.validate_source_receipt(*args)


def synthetic_bindings():
    modules={name:types.ModuleType(name) for name in m.MODULE_SOURCES}
    planner=modules['alicia_grasp_modes.silhouette_observation_planning']
    remote=modules['alicia_grasp_modes.observe_return_remote']
    refresh=modules['alicia_grasp_modes.observation_source_refresh']
    planner.SilhouetteObservationPlanningMixin=type('SilhouetteObservationPlanningMixin',(),{})
    remote.ObserveReturnRemoteMixin=type('ObserveReturnRemoteMixin',(),{})
    for symbols in m.REFRESH_BINDINGS.values():
        for symbol in symbols:setattr(refresh,symbol,object())
    for module_name,symbols in m.REFRESH_BINDINGS.items():
        for symbol in symbols:setattr(modules[module_name],symbol,getattr(refresh,symbol))
    fk=modules['alicia_grasp_modes.reachable_observation_views']
    fk.FK_PROPOSAL_BUDGET_SEC=5.;fk.generate_reachable_observation_views=lambda **kw:None
    namespace=dict(__name__='__main__',__file__=str(m.W/m.MODE_ENTRY),
        SilhouetteObservationPlanningMixin=planner.SilhouetteObservationPlanningMixin,
        ObserveReturnRemoteMixin=remote.ObserveReturnRemoteMixin)
    source='''class ModeAwareRemoteGrasp6DNode(SilhouetteObservationPlanningMixin, ObserveReturnRemoteMixin):
    def _joint_space_observation_candidates(self, prepared):
        from alicia_grasp_modes.reachable_observation_views import (
            FK_PROPOSAL_BUDGET_SEC, generate_reachable_observation_views)
'''
    exec(compile(source,str(m.W/m.MODE_ENTRY),'exec'),namespace)
    return namespace,modules


def test_actual_entry_class_and_refresh_functions_use_the_preloaded_objects(tmp_path,monkeypatch):
    monkeypatch.setattr(m,'W',tmp_path)
    namespace,modules=synthetic_bindings()
    assert m.validate_entry_bindings(namespace,modules)==m.expected_entry_bindings()
    assert not m.validate_entry_bindings(namespace,modules)['deferred_fk_import']['executed_by_startup_observer']


@pytest.mark.parametrize('change',[
    'foreign_namespace','wrong_entry','unrelated_class','mixin_shadowed','refresh_shadowed','foreign_fk_method',
    'fk_export_absent','wrong_deferred_module',
])
def test_loading_an_unused_module_alone_is_not_actual_entry_binding(change,tmp_path,monkeypatch):
    monkeypatch.setattr(m,'W',tmp_path)
    namespace,modules=synthetic_bindings()
    if change=='foreign_namespace':namespace['__name__']='preload_only'
    elif change=='wrong_entry':namespace['__file__']='/wrong.py'
    elif change=='unrelated_class':namespace['ModeAwareRemoteGrasp6DNode']=type('Unrelated',(),{})
    elif change=='mixin_shadowed':namespace['ObserveReturnRemoteMixin']=object()
    elif change=='refresh_shadowed':modules['alicia_grasp_modes.observe_return_remote'].request_binding=object()
    elif change=='foreign_fk_method':namespace['ModeAwareRemoteGrasp6DNode']._joint_space_observation_candidates=lambda self,p:None
    elif change=='fk_export_absent':del modules['alicia_grasp_modes.reachable_observation_views'].generate_reachable_observation_views
    else:
        exec(compile('def foreign(self, p):\n    from unrelated import FK_PROPOSAL_BUDGET_SEC, generate_reachable_observation_views\n',
                     str(m.W/m.MODE_ENTRY),'exec'),namespace)
        namespace['ModeAwareRemoteGrasp6DNode']._joint_space_observation_candidates=namespace['foreign']
    with pytest.raises(RuntimeError):m.validate_entry_bindings(namespace,modules)


@pytest.mark.parametrize('change',['none','wrong_path','wrong_hash','foreign_sys_module','missing_module'])
def test_four_preloaded_modules_keep_exact_file_hash_and_interpreter_ownership(tmp_path,monkeypatch,change):
    monkeypatch.setattr(m,'W',tmp_path)
    modules={};source_map={}
    for name,path in m.MODULE_SOURCES.items():
        file=tmp_path/path;file.parent.mkdir(parents=True,exist_ok=True);file.write_text('value=1\n')
        module=types.ModuleType(name);module.__file__=str(file)
        modules[name]=module;source_map[path]=m.sha(file);monkeypatch.setitem(sys.modules,name,module)
    name=next(iter(m.MODULE_SOURCES));path=m.MODULE_SOURCES[name]
    if change=='wrong_path':modules[name].__file__=str(tmp_path/'foreign.py')
    elif change=='wrong_hash':(tmp_path/path).write_text('value=2\n')
    elif change=='foreign_sys_module':monkeypatch.setitem(sys.modules,name,types.ModuleType(name))
    elif change=='missing_module':modules.pop(name)
    if change=='none':assert m.validate_loaded_modules(modules,source_map)==m.expected_module_sources(source_map)
    else:
        with pytest.raises(RuntimeError):m.validate_loaded_modules(modules,source_map)


@pytest.mark.parametrize('source',[
    'pass\n',"if __name__ == 'something_else':\n    pass\n", "if __name__ == '__main__':\n    pass\npass\n",
])
def test_no_alternate_main_guard_can_silently_bypass_the_entry_observer(source):
    with pytest.raises(RuntimeError):m.main_guard_line(source,'entry.py')


@pytest.mark.parametrize('change',['mode_before_relay','wrong_mode_code','wrong_relay_code','repeated_relay'])
def test_entry_audit_rejects_foreign_code_at_original_paths_or_wrong_sequence(change):
    relay=compile('pass','/relay.py','exec');mode=compile('pass','/mode.py','exec')
    observed=m.entry_observer(relay,mode,1,lambda *args:None,lambda value:None)
    if change!='mode_before_relay':observed.audit('exec',(relay,))
    with pytest.raises(RuntimeError):
        if change=='wrong_relay_code':observed.audit('exec',(compile('value=1','/relay.py','exec'),))
        elif change=='repeated_relay':observed.audit('exec',(relay,))
        else:observed.audit('exec',(compile('value=1','/mode.py','exec') if change=='wrong_mode_code' else mode,))


def test_entry_audit_does_not_observe_or_block_unrelated_legitimate_loading():
    observed=m.entry_observer(compile('pass','/relay.py','exec'),compile('pass','/mode.py','exec'),
        1,lambda *args:None,lambda value:None)
    observed.audit('compile',(b'arbitrary','/mode.py'))
    observed.audit('exec',(compile('value=1','/unrelated.py','exec'),))
    assert not observed.state['relay_seen'] and not observed.state['mode_seen']


@pytest.mark.parametrize('receipt_fails',[False,True])
def test_real_runpy_relay_compiler_observation_precedes_main_and_removes_trace(tmp_path,receipt_fails):
    relay_path=tmp_path/'relay.py';mode_path=tmp_path/'original_mode.py'
    mode="value=1\nif __name__ == '__main__':\n    entered_main=True\n"
    mode_path.write_text(mode)
    relay="with open(%r, 'r') as f:\n    exec(compile(f.read(), %r, 'exec'), {'__name__': __name__, '__file__': %r})\n" % (
        str(mode_path),str(mode_path),str(mode_path))
    relay_path.write_text(relay)
    observed_namespaces=[];previous_trace=sys.gettrace()
    def complete(namespace,state):
        assert sys.gettrace() is None
        assert 'entered_main' not in namespace
        observed_namespaces.append(namespace)
        if receipt_fails:raise RuntimeError('synthetic source receipt refused')
    observer=m.entry_observer(compile(relay,str(relay_path),'exec'),compile(mode,str(mode_path),'exec'),
        m.main_guard_line(mode,str(mode_path)),complete,sys.settrace)
    sys.addaudithook(observer.audit)
    try:
        if receipt_fails:
            with pytest.raises(RuntimeError,match='synthetic source receipt refused'):
                runpy.run_path(str(relay_path),run_name='__main__')
            assert 'entered_main' not in observed_namespaces[0]
            assert not observer.state['completed']
        else:
            runpy.run_path(str(relay_path),run_name='__main__')
            assert observed_namespaces[0]['entered_main'] is True
            assert observer.state['completed']
        assert sys.gettrace() is None
    finally:
        observer.state['completed']=True
        sys.settrace(previous_trace)


def ready_recording(tmp_path, monkeypatch):
    """The original wrapper's READY receipt and three real-process boundaries."""
    archive=tmp_path/'grasp_records';record=archive/'current_record'
    record.mkdir(parents=True);output=tmp_path/'runtime';output.mkdir()
    caller_pid,parent_pid,writer_pid=m.os.getpid(),m.os.getppid(),900001
    instruction=dict(path='/instructions/current.json',sha256='9'*64)
    attempt_argv=['/usr/bin/python3','-B',str(m.W/m.SELF),'attempt',
                  '--instruction',instruction['path'],'--instruction-sha256',instruction['sha256']]
    wrapper_argv=['/usr/bin/python3','-B',str(m.W/m.RECORD_LAUNCHER),
                  '--storage-backend','ssd','--root',str(archive),'--duration','600','--',*attempt_argv]
    config=dict(min_free_bytes=4831838208,upload_enabled=False,delete_enabled=False,archive_policy='local_only')
    binding=dict(backend='ssd',device='test-device',root=str(tmp_path))
    recorder_argv=['/usr/bin/python3','-u',str(m.W/m.RECORDER),'--record-dir',str(record),
        '--output',str(record/'keyframes.bag'),'--duration','600.0','--defer-finalize',
        '--config',str(archive/'archive_config.json'),'--min-free-bytes',str(config['min_free_bytes'])]
    writer_environment=dict(GRASP_RECORD_DIR=str(record),GRASP_RECORD_ROOT=str(archive),
        ROS_LOG_DIR=str(record/'recorder_ros'),ALICIA_STORAGE_BACKEND='ssd',
        ALICIA_STORAGE_IDENTITY=json.dumps(binding),PYTHONNOUSERSITE='1',PYTHONDONTWRITEBYTECODE='1')
    def evidence(pid,parent,ticks,argv,environment):
        raw=b''.join(arg.encode()+b'\0' for arg in argv)
        return dict(identity=dict(pid=pid,parent_pid=parent,start_ticks=ticks,
                                  cmdline_sha256=m.hashlib.sha256(raw).hexdigest()),
                    argv=argv,environment=environment)
    processes=dict(wrapper=evidence(parent_pid,999,'1000',wrapper_argv,{}),
        recorder=evidence(writer_pid,parent_pid,'1001',recorder_argv,writer_environment),
        attempt=evidence(caller_pid,parent_pid,'1002',attempt_argv,{}))
    ready=dict(pid=writer_pid,record_dir=str(record),bag_path=str(record/'keyframes.bag'),started_at='current')
    manifest=dict(schema=1,record_id=record.name,state='recording',recorder_closed=False,
        completed_at=None,local_data_deleted=False,
        owner=dict(pid=parent_pid,start_ticks='1000',boot_id='current-boot'),
        metadata=dict(owner_pid=parent_pid,launcher='run_recorded_grasp.py',storage=binding,
                      recording_duration_seconds=600.,command=attempt_argv))
    for path,value in ((record/'recorder_ready.json',ready),(record/'manifest.json',manifest),
                       (archive/'archive_config.json',config)):
        path.write_text(json.dumps(value))
    revision=object.__new__(m.Revision)
    revision.storage=types.SimpleNamespace(archive_root=archive,ros_log_root=tmp_path,
                                          validate=lambda *args,**kw:binding)
    revision.binding=binding;revision.contract=dict(cold_boot_id='current-boot')
    revision.sources={path:m.sha(m.W/path) for path in (m.RECORDER,m.RECORD_LAUNCHER,'tools/grasp_archive.py')}
    revision.stack=types.SimpleNamespace();revision.output=output
    revision.reference=dict(path='/revisions/current.json',sha256='8'*64)
    def current_process(_stack,pid):
        return deepcopy(next(row for row in processes.values() if row['identity']['pid']==pid))
    monkeypatch.setattr(m,'recorder_process_evidence',current_process)
    recorder=m.RecorderBinding(revision,record,instruction)
    name='/grasp_keyframe_recorder_readonly_'+str(writer_pid)+'_1793674000000'
    node=dict(processes['recorder']['identity'],uri='http://recorder:30001/')
    state=[[['/rosout',[name]]],
           [['/grasp/state',[name]],['/alicia_d/accepted_joint_states',[name]],['/tf',[name]]],
           [[name+'/get_loggers',[name]],[name+'/set_logger_level',[name]]]]
    revision.node=lambda master,n,caller:deepcopy(node)
    return types.SimpleNamespace(revision=revision,recorder=recorder,record=record,ready=ready,
        manifest=manifest,config=config,processes=processes,archive=archive,binding=binding,
        name=name,node=node,state=state,instruction=instruction)


def test_ready_recorder_captures_one_literal_ros_instance_and_receipt(tmp_path,monkeypatch):
    f=ready_recording(tmp_path,monkeypatch)
    assert f.recorder.graph_owner(None,'/attempt',f.state)==f.name
    receipt=m.read_ref(f.recorder.reference)
    assert receipt['ros_owner']['node']==f.node and receipt['recorder_ready']==m.ref(f.record/'recorder_ready.json')
    assert receipt['processes']['wrapper']['identity']['start_ticks']==f.manifest['owner']['start_ticks']
    assert receipt['memory_attestation'] is False
    assert f.recorder.graph_owner(None,'/attempt',f.state)==f.name


@pytest.mark.parametrize('change',[
    'foreign_parent','reused_writer_pid','reused_wrapper_pid','wrong_boot','other_record','other_bag',
    'short_duration','wrapper_short_duration','other_entry','added_command_flag','other_config',
    'reduced_free_reserve','missing_defer_finalize','other_storage','wrong_recorder_environment',
    'different_attempt_command','already_finalized','wrapper_without_no_bytecode','recorder_starts_after_attempt',
])
def test_ready_chain_rejects_foreign_reused_or_unrecorded_attempts(tmp_path,monkeypatch,change):
    f=ready_recording(tmp_path,monkeypatch)
    if change=='foreign_parent':f.processes['recorder']['identity']['parent_pid']+=1
    elif change=='reused_writer_pid':f.processes['recorder']['identity']['start_ticks']='1003'
    elif change=='reused_wrapper_pid':f.processes['wrapper']['identity']['start_ticks']='999'
    elif change=='wrong_boot':f.manifest['owner']['boot_id']='earlier-boot'
    elif change=='other_record':f.ready['record_dir']=str(f.archive/'older_record')
    elif change=='other_bag':f.ready['bag_path']=str(f.record/'other.bag')
    elif change=='short_duration':f.manifest['metadata']['recording_duration_seconds']=60.
    elif change=='wrapper_short_duration':
        argv=f.processes['wrapper']['argv'];argv[argv.index('--duration')+1]='60'
    elif change=='other_entry':f.processes['recorder']['argv'][2]='/tmp/lookalike_recorder.py'
    elif change=='added_command_flag':f.processes['recorder']['argv'].append('__name:=fake')
    elif change=='other_config':
        argv=f.processes['recorder']['argv'];argv[argv.index('--config')+1]='/tmp/other.json'
    elif change=='reduced_free_reserve':f.processes['recorder']['argv'][-1]='0'
    elif change=='missing_defer_finalize':f.processes['recorder']['argv'].remove('--defer-finalize')
    elif change=='other_storage':f.manifest['metadata']['storage']={}
    elif change=='wrong_recorder_environment':f.processes['recorder']['environment']['GRASP_RECORD_DIR']='/old'
    elif change=='different_attempt_command':f.manifest['metadata']['command']=['/usr/bin/true']
    elif change=='already_finalized':f.manifest['state']='complete'
    elif change=='wrapper_without_no_bytecode':f.processes['wrapper']['argv'].remove('-B')
    else:f.processes['recorder']['identity']['start_ticks']='1003'
    with pytest.raises(RuntimeError):
        m.validate_recorder_chain(f.ready,f.manifest,f.record,f.archive,f.binding,f.config,f.processes,'current-boot')


@pytest.mark.parametrize('field',['pid','parent_pid','start_ticks','cmdline_sha256','uri'])
def test_recorder_ros_process_replacement_after_capture_is_rejected(tmp_path,monkeypatch,field):
    f=ready_recording(tmp_path,monkeypatch);f.recorder.graph_owner(None,'/attempt',f.state)
    f.node[field]=321 if field in ('pid','parent_pid') else 'replaced'
    with pytest.raises(RuntimeError):f.recorder.graph_owner(None,'/attempt',f.state)


@pytest.mark.parametrize('change',['control_publisher','control_service','shared_logger_service',
                                  'additional_logger_name','removed_subscription','missing_node','second_same_pid_name'])
def test_recorder_exception_cannot_hide_control_ownership_or_new_nodes(tmp_path,monkeypatch,change):
    f=ready_recording(tmp_path,monkeypatch)
    if change not in ('second_same_pid_name',):f.recorder.graph_owner(None,'/attempt',f.state)
    if change=='control_publisher':f.state[0].append(['/joint_commands',[f.name]])
    elif change=='control_service':f.state[2].append(['/grasp/start',[f.name]])
    elif change=='shared_logger_service':f.state[2][0][1].append('/foreign')
    elif change=='additional_logger_name':f.state[2].append([f.name+'/tf2_frames',[f.name]])
    elif change=='removed_subscription':f.state[1].pop()
    elif change=='missing_node':f.state[:]=[[],[],[]]
    else:f.state[1].append(['/tf',[f.name[:-1]+'1']])
    with pytest.raises(RuntimeError):f.recorder.graph_owner(None,'/attempt',f.state)


@pytest.mark.parametrize('change',['ready_bytes','manifest_bytes','writer_ticks','wrapper_ticks','recording_ended','config_bytes'])
def test_frozen_ready_recording_is_rechecked_at_each_attempt_boundary(tmp_path,monkeypatch,change):
    f=ready_recording(tmp_path,monkeypatch);f.recorder.graph_owner(None,'/attempt',f.state)
    if change=='ready_bytes':(f.record/'recorder_ready.json').write_text('{}')
    elif change=='manifest_bytes':(f.record/'manifest.json').write_text('{}')
    elif change=='config_bytes':(f.archive/'archive_config.json').write_text('{}')
    elif change=='recording_ended':(f.record/'recorder_outcome.json').write_text('{}')
    else:f.processes['recorder' if change=='writer_ticks' else 'wrapper']['identity']['start_ticks']='99999'
    with pytest.raises(RuntimeError):f.recorder.graph_owner(None,'/attempt',f.state)


@pytest.mark.parametrize('missing',['recorder_ready.json','manifest.json'])
def test_attempt_has_no_recorder_exception_without_current_recording_evidence(tmp_path,monkeypatch,missing):
    f=ready_recording(tmp_path,monkeypatch);(f.record/missing).unlink()
    with pytest.raises((OSError,RuntimeError)):
        m.RecorderBinding(f.revision,f.record,f.instruction)


def recorder_runtime_graph(f,monkeypatch):
    """Use the actual r3 graph; replace only process/ROS/storage I/O boundaries."""
    revision=f.revision
    retained=['/motion_gateway','/alicia_d_driver_node','/grasp_task_node','/supervisor_camera',
              '/alicia_supervisor_gui','/grasp_mode_router']+['/retained_'+str(i) for i in range(10)]
    before={name:dict(pid=100+i,parent_pid=90,start_ticks=str(100+i),cmdline_sha256='1'*64,
                      uri='http://node-'+str(i)+'/') for i,name in enumerate(retained)}
    before[m.REMOTE]=dict(pid=200,parent_pid=90,start_ticks='200',cmdline_sha256='2'*64,uri='http://old/')
    current=deepcopy(before)
    current[m.REMOTE]=dict(pid=300,parent_pid=80,start_ticks='300',cmdline_sha256='3'*64,uri='http://new/')
    alias='/move_group_commander_wrappers_123'
    aliases={alias:dict(current['/motion_gateway'],uri='http://gateway-alias/')}
    core=dict(MainPID='90',InvocationID='c'*32,ControlGroup='/core',ActiveState='active',SubState='running')
    remote_service=dict(MainPID='300',InvocationID='r'*32,ControlGroup='/remote',ActiveState='active',SubState='running')
    simulation=dict(pid=500,invocation_id='s'*32,control_group='/simulation')
    revision.baseline=dict(nodes=before,core_unit='core',core_service=core,master_identity=dict(pid=50),simulation=simulation)
    revision.startup=dict(components=dict(simulation=dict(unit='simulation')))
    revision.contract.update(pycache_prefix='/old/cache',current_sha256={str(m.W/m.RELAY):'4'*64})
    revision.session=Path('/old/session')
    revision.config=dict(parameters={'/camera/color_topic':'/supervisor/camera/color/image_raw',
                                     '/camera/depth_topic':'/supervisor/camera/depth/image_raw'})
    properties={'core':core,'remote':remote_service,'simulation':dict(MainPID='500',InvocationID='s'*32,ControlGroup='/simulation')}
    revision.stack=types.SimpleNamespace(properties=lambda unit:deepcopy(properties[unit]),
                                        process=lambda pid:dict(pid=50),in_group=lambda *args:True)
    identities=dict(current,**aliases);identities[f.name]=f.node
    revision.node=lambda master,name,caller:deepcopy(identities[name])
    (revision.output/'source_start.json').write_text('{}')
    monkeypatch.setattr(m,'validate_source_receipt',lambda *args:None)
    old_environment=dict(PYTHONPYCACHEPREFIX='/old/cache',PYTHONDONTWRITEBYTECODE='1',
                         PYTHONNOUSERSITE='1',ROS_LOG_DIR='/old/session/core_ros')
    new_environment=dict(PYTHONPYCACHEPREFIX=str(revision.output/'unused_python_cache'),
        PYTHONDONTWRITEBYTECODE='1',PYTHONNOUSERSITE='1',ROS_LOG_DIR=str(revision.output/'remote_ros'),
        R27_REMOTE_REVISION_SHA256=revision.reference['sha256'])
    real_path=Path
    class ProcPath:
        def __init__(self,parts=()):self.parts=parts
        def __truediv__(self,part):return ProcPath(self.parts+(str(part),))
        def read_bytes(self):
            assert self.parts[-1]=='environ'
            environment=new_environment if self.parts[0]=='300' else old_environment
            return b''.join((key+'='+value).encode()+b'\0' for key,value in environment.items())
    monkeypatch.setattr(m,'Path',lambda value:ProcPath() if str(value)=='/proc' else real_path(value))
    owners={'/alicia_d/accepted_joint_states':'/alicia_d_driver_node','/grasp/state':'/grasp_task_node',
        '/alicia_d/control_reference_epoch':'/alicia_d_driver_node','/alicia_d/motion_enabled':'/alicia_d_driver_node',
        '/alicia_d/actuation_status':'/alicia_d_driver_node','/supervisor/camera/color/image_raw':'/supervisor_camera',
        '/supervisor/camera/depth/image_raw':'/supervisor_camera','/gui/joint_direct_mode':'/alicia_supervisor_gui'}
    for topic,owner in owners.items():f.state[0].append([topic,[owner]])
    f.state[1].append(['/retained_registry',list(current)+list(aliases)])
    master=types.SimpleNamespace(getSystemState=lambda:deepcopy(f.state),getPid=lambda:50)
    acceptance=dict(nodes=current,auxiliary_nodes=aliases,remote_service=dict(unit='remote',properties=remote_service),
        core_unit='core',core_service=core,master_identity=dict(pid=50),state=dict(epoch_ns=100))
    ctx=object.__new__(m.AttemptContext)
    ctx.rev=revision;ctx.stack=revision.stack;ctx.recorder=f.recorder;ctx.acceptance=acceptance
    ctx.validate_contract=lambda **kw:None
    ctx.health=types.SimpleNamespace(check_binding=lambda *args:None,observe=lambda *args:{},
        load_binding=lambda *args:{},evaluate=lambda *args:dict(passed=True,finished_ns=m.time.time_ns()))
    ctx.remote={};ctx.remote_ref=dict(path='/current/remote.json',sha256='5'*64)
    ctx.idle=types.SimpleNamespace(OWNERS=dict(joint='/alicia_d_driver_node',epoch='/alicia_d_driver_node',
                                             manual='/alicia_supervisor_gui',task='/grasp_task_node'))
    return ctx,master


@pytest.mark.parametrize('stage',['reload','accept'])
def test_recorder_is_not_an_exception_during_reload_or_accept(tmp_path,monkeypatch,stage):
    f=ready_recording(tmp_path,monkeypatch);ctx,master=recorder_runtime_graph(f,monkeypatch)
    kwargs={} if stage=='reload' else dict(remote=ctx.acceptance['nodes'][m.REMOTE],service=ctx.acceptance['remote_service'])
    with pytest.raises(RuntimeError,match='missing or extra owners'):
        f.revision.graph(master,'/caller',expected_aliases=ctx.acceptance['auxiliary_nodes'],**kwargs)


@pytest.mark.parametrize('change',['foreign_owner','extra_control_publisher','extra_control_service'])
def test_whole_attempt_graph_still_rejects_other_owners(tmp_path,monkeypatch,change):
    f=ready_recording(tmp_path,monkeypatch);ctx,master=recorder_runtime_graph(f,monkeypatch)
    if change=='foreign_owner':f.state[1].append(['/tf',['/another_observer']])
    elif change=='extra_control_publisher':f.state[0].append(['/joint_commands',[f.name]])
    else:f.state[2].append(['/grasp/start',[f.name]])
    with pytest.raises(RuntimeError):ctx.recheck(master,'/attempt')


def test_original_preflight_observe_rechecks_the_live_ready_recorder_before_mode_transfer(tmp_path,monkeypatch):
    f=ready_recording(tmp_path,monkeypatch);ctx,master=recorder_runtime_graph(f,monkeypatch)
    entry=m.load_source(m.ENTRY,{m.ENTRY:m.sha(m.W/m.ENTRY)})
    # The test drives the original preflight and observe, the r3 Context and
    # its real whole-graph method. Only sensor/RPC/process boundaries are fake.
    bootstrap=types.ModuleType('alicia_flexible_grasp.robot.actuation_bootstrap')
    bootstrap.PENDING_BOOTSTRAP_STATES=frozenset()
    monkeypatch.setitem(sys.modules,bootstrap.__name__,bootstrap)
    monkeypatch.setitem(sys.modules,'alicia_grasp_modes.selection',selection)
    monkeypatch.setattr(entry,'validate_automatic_entry_snapshot',lambda *args:{'offline_fixture':True})
    ctx.acceptance_ref=dict(path='/accepted.json',sha256='a'*64);ctx.release_ref=dict(path='/release.json',sha256='b'*64)
    ctx.instruction_ref=f.instruction;ctx.revision_ref=None;ctx.boundary=object()
    session=entry.Session(ctx,f.record)
    caller='/current_recorded_grasp_'+str(m.os.getpid())+'_1793674000000'
    now=m.time.time_ns();stamp=types.SimpleNamespace(to_nsec=lambda:100)
    topics=[('joint','/alicia_d/accepted_joint_states',object),('epoch','/alicia_d/control_reference_epoch',object),
            ('manual','/gui/joint_direct_mode',object),('task','/grasp/state',object)]
    messages=dict(joint=types.SimpleNamespace(),epoch=types.SimpleNamespace(stamp=stamp),
                  manual=types.SimpleNamespace(data=True),task=types.SimpleNamespace(active=False))
    selected=dict(mode='unknown',strategy='observe_return',generation=1,stamp_ns=100)
    ros=types.SimpleNamespace(get_name=lambda:caller,is_shutdown=lambda:False,
        Time=types.SimpleNamespace(now=lambda:types.SimpleNamespace(to_nsec=lambda:now)),
        get_param=lambda name:selected if name=='/grasp_mode/selection' else True,
        wait_for_message=lambda topic,kind,timeout:messages[next(key for key,name,_ in topics if name==topic)])
    def connect():
        session.rospy=ros;session.master=master;session.topics=topics
        session.samples=[dict(stamp_ns=now-i) for i in range(20)]
        session.states={key:(message,now) for key,message in messages.items()}
        f.state[1].append(['/attempt_observation',[caller]])
    session.connect=connect;session.policy=lambda **kw:{}
    session.receive=lambda key,message:None
    saves=[];session.save=lambda:saves.append(deepcopy(session.report))
    session.preflight()
    assert saves[-1]['before']['manual_parameter'] is True
    assert f.recorder.reference is not None and session.automatic_requested is False
    # The imports-only prewarm creates no ROS node; the subsequent original
    # observe/select rechecks therefore see the same exact recorded graph.
    session.observe();ctx.recheck(master,caller)
    assert f.recorder.owner['name']==f.name and ctx.acceptance['auxiliary_nodes']
