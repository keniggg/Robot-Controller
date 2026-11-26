"""Offline negative/ownership contracts for the finite R27 runtime adapter."""
import ast
from copy import deepcopy
import importlib.util
import json
from pathlib import Path
import types

import pytest


PATH = Path(__file__).resolve().parents[1]/'compute_pair_revision.py'
spec = importlib.util.spec_from_file_location('r27_remote_revision_under_test', PATH)
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
selection_spec=importlib.util.spec_from_file_location('r27_original_selection',m.W/m.SELECTION)
selection=importlib.util.module_from_spec(selection_spec)
selection_spec.loader.exec_module(selection)


def sources():
    before = {m.PRODUCTION:'22d7b723de763c13a722f7ba8747b4daeb9930bfc07732e8fb0cd5a2bc55e750',
              'src/retained_driver.cpp':'0'*64}
    after = dict(before, **{m.PRODUCTION:'1'*64,m.NEW_TEST:'2'*64,m.SELF:'3'*64,m.TEST:'4'*64})
    review = dict(kind='r27_offline_source_review',reviewed=True,
        baseline_release=dict(path='/frozen/r26.json',sha256=m.BASELINE_RELEASE_SHA),
        source_sha256=after,changed_sources=m.source_delta(before,after),
        additional_source_files=[m.SELF,m.TEST])
    return before,after,review


def nodes():
    before = {('/retained_%d'%i):dict(pid=100+i,parent_pid=90,start_ticks=str(900+i),
               cmdline_sha256='0'*64,uri='http://retained-%d/'%i) for i in range(16)}
    before[m.REMOTE] = dict(pid=200,parent_pid=90,start_ticks='1000',cmdline_sha256='1'*64,uri='http://old/')
    after = deepcopy(before)
    after[m.REMOTE] = dict(pid=300,parent_pid=80,start_ticks='2000',cmdline_sha256='2'*64,uri='http://new/')
    service = dict(ActiveState='active',SubState='running',MainPID='300',ControlGroup='/new.service')
    return before,after,service


def test_exact_single_production_delta_and_new_regression_is_accepted():
    before,after,review=sources()
    assert m.validate_source_delta(before,after,review)==m.source_delta(before,after)


@pytest.mark.parametrize('path',[
    'src/alicia_flexible_grasp_supervisor/scripts/motion_gateway_node.py',
    'src/real-arm/alicia_d_driver/src/alicia_d_driver_node.cpp',
    'src/alicia_grasp_modes/scripts/mode_aware_remote_grasp6d.py',
    'tools/full_stack_start.py', 'tools/run_recorded_manual_grasp.py',
    'src/alicia_grasp_modes/tests/test_silhouette_observation_planning.py',
])
def test_a_review_cannot_extend_the_production_or_test_delta(path):
    before,after,review=sources();after[path]='5'*64
    review['source_sha256']=after;review['changed_sources']=m.source_delta(before,after)
    with pytest.raises(RuntimeError,match='exceeds single planner'):
        m.validate_source_delta(before,after,review)


@pytest.mark.parametrize('path',[m.PRODUCTION,m.NEW_TEST])
def test_both_business_change_and_its_new_test_are_required(path):
    before,after,review=sources()
    if path in before:after[path]=before[path]
    else:after.pop(path)
    review['changed_sources']=m.source_delta(before,after)
    with pytest.raises(RuntimeError,match='must change together'):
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
        remote_startup_binding=dict(path=str(output/'remote_startup_binding.json'),sha256='7'*64))
    deployed=dict(common,kind='r27_compute_pair_reload')
    accepted=deepcopy(dict(common,kind='r27_compute_pair_acceptance',typed_initial_contract_ready=True,
        reload=reload_ref,source_manifest=release,contract=contract))
    return [acceptance_ref,accepted,revision,output,release,contract,review,reload_ref,deployed]


def test_actual_typed_acceptance_and_reload_share_one_immutable_revision_chain():
    m.validate_acceptance_chain(*chain_fixture())


@pytest.mark.parametrize('case',[
    'foreign_acceptance_path','foreign_reload_path','old_full_acceptance','untyped','failed_acceptance',
    'failed_reload','foreign_reload_revision','different_reload_ref','different_release','different_contract',
    'different_review','different_remote','different_alias','different_unit','different_binding','different_epoch',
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
    with pytest.raises(RuntimeError):m.validate_acceptance_chain(*args)
