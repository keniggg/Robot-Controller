"""Explicit Mock loader/observer contracts; no devices, ROS or physical steps.

The selection tests use inert temporary module files, never execute them, and
declare a Mock workspace and kernel identity. Install tests inject imports;
they are not actual production import acceptance. The real whole-task entry
must separately prove candidate imports and physical/wire calls.
"""
from copy import deepcopy
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import sys
import threading
from types import FunctionType, ModuleType, SimpleNamespace as NS

import pytest


def _json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, sort_keys=True, indent=2)+'\n')


@pytest.fixture
def subject(monkeypatch):
    # Works both in the reviewed staging directory and after root applies the
    # same bytes beside the new runtime loader in simulation_validation.
    path = Path(__file__).with_name('production_candidate_loader.py')
    name = 'simulation_validation._production_loader_unit_subject'
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, name, module)
    spec.loader.exec_module(module)
    monkeypatch.delenv('INTEGRATED_SOURCE_MANIFEST', raising=False)
    return module


@pytest.fixture
def selection_case(subject, monkeypatch, tmp_path):
    m = subject
    workspace = tmp_path/'mock_workspace'
    root = workspace/'.runtime/reviewed_mock_candidate'
    robot = root/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot'
    robot.mkdir(parents=True)
    original = workspace/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/contact_linear_compensation.py'
    original.parent.mkdir(parents=True)
    original.write_text('# retained Mock original, never imported\n')
    modules = {}
    for name in m.NAMES:
        path = robot/(name+'.py')
        path.write_text('# inert Mock '+name+', never executed\n')
        modules[m.PACKAGE+'.'+name] = m.reference(path)
    patch = root/'candidate.patch'
    patch.write_text('Mock source-bound patch evidence\n')
    criteria_path, checks_path = tmp_path/'criteria.json', tmp_path/'checks.json'
    record_path, manifest_path = tmp_path/'record.json', tmp_path/'manifest.json'
    criteria = dict(candidate_patch=m.reference(patch),
        candidate_sources={r['path']: r['sha256'] for r in modules.values()})
    checks = dict(all_passed=True, exact_collected_test_coverage=True,
        total_collected=2, total_executed=2, total_failures=0,
        total_errors=0, total_skipped=0, candidate_patch_applied=False,
        production_deployed=False, records=[dict(stage='run',complete=True,
            isolation=dict(passed=True),modules={n: modules[m.PACKAGE+'.'+n] for n in m.NAMES})])
    record = dict(schema=1, kind=m.KIND, policy=m.POLICY, candidate_root=str(root),
        modules=modules, original_sources={str(original):m.reference(original)['sha256']},
        patch=m.reference(patch), targeted_checks={}, hardware_connected=False,
        production_applied=False)
    manifest = dict(canonical_source_sha256={
        str(original):m.reference(original)['sha256'],
        str(Path(m.__file__).resolve()):m.reference(m.__file__)['sha256'],
        **{r['path']:r['sha256'] for r in modules.values()}})
    c = NS(m=m, workspace=workspace, root=root, robot=robot, original=original,
        modules=modules, patch=patch, criteria=criteria, checks=checks,
        record=record, manifest=manifest, criteria_path=criteria_path,
        checks_path=checks_path, record_path=record_path, manifest_path=manifest_path)

    def refresh():
        _json(criteria_path, criteria)
        checks['criteria'] = m.reference(criteria_path)
        _json(checks_path, checks)
        record['targeted_checks'] = m.reference(checks_path)
        _json(record_path, record)
        manifest[m.MANIFEST_KEY] = m.reference(record_path)
        manifest['canonical_source_sha256'][str(record_path)] = m.reference(record_path)['sha256']
        _json(manifest_path, manifest)

    c.refresh = refresh
    monkeypatch.setattr(m, 'WORKSPACE', workspace)
    monkeypatch.setenv('INTEGRATED_SOURCE_MANIFEST', str(manifest_path))
    monkeypatch.setenv('INTEGRATED_SANDBOX','1')
    monkeypatch.setenv('INTEGRATED_HOST_NET_NS','net:[explicit-mock-host]')
    real_readlink = os.readlink
    monkeypatch.setattr(m.os,'readlink',lambda p: 'net:[explicit-mock-private]'
        if p == '/proc/self/ns/net' else real_readlink(p))
    refresh()
    return c


def test_no_manifest_is_default_off_without_import_or_audit(subject):
    assert subject.selected() is False
    assert subject.install_from_manifest() is None
    assert subject.source_bindings() == {}
    assert subject.audit_status() is None
    assert subject.import_receipt() is None


@pytest.mark.parametrize('value', ({}, {'canonical_source_sha256':{}}))
def test_manifest_without_selection_is_default_off(subject,monkeypatch,tmp_path,value):
    path=tmp_path/'default.json';_json(path,value)
    monkeypatch.setenv('INTEGRATED_SOURCE_MANIFEST',str(path))
    monkeypatch.delenv('INTEGRATED_SANDBOX',raising=False)
    assert subject.selected() is False


def test_valid_source_bound_mock_record_selects_only_fixed_roles(selection_case):
    c=selection_case
    before={name:sys.modules.get(name) for name in c.modules}
    value=c.m._selection()
    assert value['record_ref'] == c.m.reference(c.record_path)
    assert value['modules'] == c.modules
    assert value['original'] == c.m.reference(c.original)
    assert c.m.selected() is True
    assert {name:sys.modules.get(name) for name in c.modules} == before


@pytest.mark.parametrize('key,value', (
    ('schema',True),('schema',2),('kind','other'),('policy','other'),
    ('hardware_connected',True),('production_applied',True),('unexpected',0),
))
def test_record_scope_or_schema_cannot_authorize_a_candidate(selection_case,key,value):
    c=selection_case;c.record[key]=value;c.refresh()
    with pytest.raises(ValueError):c.m._selection()


@pytest.mark.parametrize('fault', ('not_sandbox','no_host_namespace','same_namespace','no_namespace'))
def test_selected_candidate_requires_declared_kernel_boundary(selection_case,monkeypatch,fault):
    c=selection_case
    original_readlink = c.m.os.readlink
    if fault=='not_sandbox':monkeypatch.setenv('INTEGRATED_SANDBOX','0')
    elif fault=='no_host_namespace':monkeypatch.delenv('INTEGRATED_HOST_NET_NS')
    elif fault=='same_namespace':
        monkeypatch.setattr(c.m.os,'readlink',lambda p:'net:[explicit-mock-host]'
            if p == '/proc/self/ns/net' else original_readlink(p))
    else:
        monkeypatch.setattr(c.m.os,'readlink',lambda p:''
            if p == '/proc/self/ns/net' else original_readlink(p))
    with pytest.raises(ValueError, match='kernel isolation|private network namespace'):
        c.m._selection()


@pytest.mark.parametrize('fault', ('extra_module','missing_module','outside_root','wrong_module_path','extra_original'))
def test_role_and_canonical_root_whitelists_remain_mandatory(selection_case,fault,tmp_path):
    c=selection_case
    if fault=='extra_module':c.record['modules'][c.m.PACKAGE+'.other']=c.modules[next(iter(c.modules))]
    elif fault=='missing_module':del c.record['modules'][c.m.PACKAGE+'.contact_geometry_baseline']
    elif fault=='outside_root':c.record['candidate_root']=str(tmp_path)
    elif fault=='wrong_module_path':
        c.record['modules'][c.m.PACKAGE+'.contact_geometry_baseline']=c.m.reference(c.original)
    else:c.record['original_sources'][str(c.patch)]=c.m.reference(c.patch)['sha256']
    c.refresh()
    with pytest.raises((ValueError,KeyError)):c.m._selection()


@pytest.mark.parametrize('fault', ('relative','sha','extra_ref_field','record_unbound','loader_unbound','module_unbound'))
def test_every_selected_reference_is_exact_and_bound(selection_case,fault):
    c=selection_case
    if fault=='relative':c.manifest[c.m.MANIFEST_KEY]['path']='record.json'
    elif fault=='sha':c.manifest[c.m.MANIFEST_KEY]['sha256']='0'*64
    elif fault=='extra_ref_field':c.manifest[c.m.MANIFEST_KEY]['unexpected']=True
    elif fault=='record_unbound':del c.manifest['canonical_source_sha256'][str(c.record_path)]
    elif fault=='loader_unbound':del c.manifest['canonical_source_sha256'][str(Path(c.m.__file__).resolve())]
    else:del c.manifest['canonical_source_sha256'][next(iter(c.modules.values()))['path']]
    _json(c.manifest_path,c.manifest)
    with pytest.raises((ValueError,KeyError)):c.m._selection()


@pytest.mark.parametrize('key,value', (
    ('all_passed',False),('exact_collected_test_coverage',False),
    ('total_executed',1),('total_failures',1),('total_errors',1),
    ('total_skipped',1),('production_deployed',True),('candidate_patch_applied',True),
))
def test_incomplete_or_deployed_directed_proof_is_rejected(selection_case,key,value):
    c=selection_case;c.checks[key]=value;c.refresh()
    with pytest.raises(ValueError):c.m._selection()


@pytest.mark.parametrize('fault', ('no_run','wrong_import','wrong_patch','wrong_source'))
def test_proof_must_have_exercised_this_exact_candidate(selection_case,fault):
    c=selection_case
    if fault=='no_run':c.checks['records']=[]
    elif fault=='wrong_import':c.checks['records'][0]['modules']['contact_geometry_baseline']=c.m.reference(c.original)
    elif fault=='wrong_patch':c.criteria['candidate_patch']=c.m.reference(c.original)
    else:c.criteria['candidate_sources'][next(iter(c.modules.values()))['path']]='0'*64
    c.refresh()
    with pytest.raises(ValueError):c.m._selection()


def test_cached_selection_does_not_reparse_large_proof_but_still_checks_bytes(selection_case,monkeypatch):
    c=selection_case
    raw=c.checks_path.read_bytes();original_loads=c.m.json.loads;proof_parses=[]
    def loads(value,*args,**kwargs):
        if value==raw:proof_parses.append(True)
        return original_loads(value,*args,**kwargs)
    monkeypatch.setattr(c.m.json,'loads',loads)
    one=c.m._selection();two=c.m._selection()
    assert one['record_ref']==two['record_ref'] and len(proof_parses)==1
    c.checks_path.write_bytes(raw+b' ')
    with pytest.raises(ValueError):c.m._selection()


@pytest.mark.parametrize('which', ('record','criteria','patch','original','helper','mixin'))
def test_cached_selection_does_not_accept_mutated_source_or_evidence(selection_case,which):
    c=selection_case;c.m._selection()
    path={'record':c.record_path,'criteria':c.criteria_path,'patch':c.patch,
        'original':c.original,'helper':Path(c.modules[c.m.PACKAGE+'.contact_geometry_baseline']['path']),
        'mixin':Path(c.modules[c.m.PACKAGE+'.contact_linear_compensation']['path'])}[which]
    path.write_bytes(path.read_bytes()+b'\n')
    with pytest.raises(ValueError):c.m._selection()


@pytest.fixture
def installed_case(subject,monkeypatch,tmp_path):
    """Mock imports only; real observer/files and identity state machine."""
    m=subject
    out=tmp_path/'audit';out.mkdir()
    monkeypatch.setenv('SIMULATION_VALIDATION_OUTPUT',str(out))
    def callee(node,context,trajectory,sample,reference_domain):
        return NS(positions=[0.]*6,velocities=[0.]*6,accelerations=[0.]*6)
    # Clone inert stdlib code with private globals as a Mock handler identity;
    # it is never called and does not change the stdlib module's globals. No
    # generated executable source file is needed by this component test.
    handler=FunctionType(Path.read_text.__code__,dict(Path.read_text.__globals__),
        name='mock_contact_handler',argdefs=Path.read_text.__defaults__)
    class MockHandler:
        _handle_contact_linear=handler
    helper=ModuleType(m.PACKAGE+'.contact_geometry_baseline')
    helper.__file__=str(Path(callee.__code__.co_filename).resolve())
    helper.geometry_baseline=callee
    mixin=ModuleType(m.PACKAGE+'.contact_linear_compensation')
    mixin.__file__=str(Path(Path.read_text.__code__.co_filename).resolve())
    mixin.ContactLinearCompensationGateway=MockHandler
    record=tmp_path/'import-record.json';_json(record,{'explicit_mock':True})
    original=tmp_path/'retained-original.py';original.write_text('# inert original\n')
    robot=tmp_path/'mock-robot';robot.mkdir()
    selection=dict(record_ref=m.reference(record),modules={
        m.PACKAGE+'.contact_geometry_baseline':m.reference(helper.__file__),
        m.PACKAGE+'.contact_linear_compensation':m.reference(mixin.__file__)},
        original=m.reference(original),loader_ref=m.reference(m.__file__),robot=robot)
    package=ModuleType(m.PACKAGE);package.__path__=[]
    calls=[]
    real_import=m.importlib.import_module
    for name in m.NAMES:monkeypatch.delitem(sys.modules,m.PACKAGE+'.'+name,raising=False)
    def import_module(name,*args,**kwargs):
        calls.append(name)
        if name==m.PACKAGE:return package
        if name==helper.__name__:
            monkeypatch.setitem(sys.modules,name,helper);return helper
        if name==mixin.__name__:
            mixin.geometry_baseline=helper.geometry_baseline
            handler.__globals__['geometry_baseline']=helper.geometry_baseline
            monkeypatch.setitem(sys.modules,name,mixin);return mixin
        return real_import(name,*args,**kwargs)
    monkeypatch.setattr(m.importlib,'import_module',import_module)
    monkeypatch.setattr(m,'_selection',lambda:selection)
    return NS(m=m,selection=selection,helper=helper,mixin=mixin,package=package,
              handler=MockHandler,callee=callee,import_calls=calls,out=out)


@pytest.mark.parametrize('name', ('contact_geometry_baseline','contact_linear_compensation'))
def test_loading_after_an_original_module_is_present_is_rejected(installed_case,monkeypatch,name):
    c=installed_case
    monkeypatch.setitem(sys.modules,c.m.PACKAGE+'.'+name,ModuleType('explicit_old_module'))
    with pytest.raises(ValueError):c.m.install_from_manifest()
    assert c.import_calls==[]


def test_install_is_idempotent_and_source_binding_includes_four_actual_refs(installed_case):
    c=installed_case
    one=c.m.install_from_manifest();two=c.m.install_from_manifest()
    assert one==two
    assert c.import_calls.count(c.m.PACKAGE+'.contact_geometry_baseline')==1
    assert c.import_calls.count(c.m.PACKAGE+'.contact_linear_compensation')==1
    refs=c.m.source_bindings()
    assert refs=={r['path']:r['sha256'] for r in [one['record'],one['loader_source'],*one['actual_module_sources'].values()]}
    assert len(refs)==4
    assert c.m.import_receipt() and c.m.audit_status()['calls_seen']==0
    assert c.m.verify_gateway(c.handler())['helper_is_observed_production_function'] is True
    c.m.assert_current(one)


def test_returned_binding_cannot_mutate_active_authority(installed_case):
    c=installed_case;one=c.m.install_from_manifest();expected=deepcopy(one)
    one['actual_module_sources'][c.m.PACKAGE+'.contact_geometry_baseline']['sha256']='0'*64
    assert c.m.install_from_manifest()==expected


@pytest.mark.parametrize('fault', ('helper','mixin_alias','handler','record'))
def test_active_code_or_selection_swap_is_rejected(installed_case,fault):
    c=installed_case;c.m.install_from_manifest()
    if fault=='helper':c.helper.geometry_baseline=lambda *a:None
    elif fault=='mixin_alias':c.mixin.geometry_baseline=lambda *a:None
    elif fault=='handler':c.handler._handle_contact_linear=lambda *a:None
    else:c.selection['record_ref']=dict(c.selection['record_ref'],sha256='0'*64)
    with pytest.raises(ValueError):c.m.source_bindings()


@pytest.fixture
def observer_case(subject,monkeypatch,tmp_path):
    m=subject;counter=[]
    def snapshot(args):
        sample=args['sample'];trajectory=args['trajectory']
        return dict(reference_domain=args['reference_domain'],
            trajectory_sha256=m.digest(trajectory),sample_sha256=m.digest(sample),
            source_stamps={k:v for k,v in sample.items() if 'stamp' in k or k.endswith('_ns')})
    monkeypatch.setattr(m,'_snapshot',snapshot)
    def make(original):
        root=tmp_path/('observer_%d'%len(counter));root.mkdir();counter.append(root)
        monkeypatch.setenv('SIMULATION_VALIDATION_OUTPUT',str(root))
        ref=m.reference(__file__)
        binding=dict(record=ref,loader_source=m.reference(m.__file__),
            actual_module_sources={m.PACKAGE+'.contact_geometry_baseline':ref})
        audit=m._Audit(binding,original);audit.seal_import()
        inputs=dict(node=object(),context={},trajectory={'positions':[0.]*6},
            sample={'sdk_stamp_ns':123,'epoch_ns':99,'note':'unchanged'},reference_domain='physical')
        return NS(audit=audit,observed=audit.wrap(),inputs=inputs,root=root,
            read=lambda n:json.loads((audit.root/('call_%06d.json'%n)).read_text()))
    return NS(m=m,make=make)


@pytest.mark.parametrize('domain', ('physical','wire'))
def test_observer_calls_once_with_original_objects_and_returns_same_object(observer_case,domain):
    c=observer_case;calls=[];result=NS(positions=[0.]*6,velocities=[0.]*6,accelerations=[0.]*6)
    def original(node,context,trajectory,sample,reference_domain):
        calls.append((node,context,trajectory,sample,reference_domain));return result
    x=c.make(original);x.inputs['reference_domain']=domain;before=deepcopy({k:v for k,v in x.inputs.items() if k!='node'})
    assert x.observed(**x.inputs) is result and len(calls)==1
    for i,key in enumerate(('node','context','trajectory','sample')):assert calls[0][i] is x.inputs[key]
    assert {k:v for k,v in x.inputs.items() if k!='node'}==before
    row=x.read(1);status=x.audit.status()
    assert row['accepted'] and row['original_invocations']==1 and row['returned_value_is_original_result']
    assert row['trajectory_modified'] is False and row['sample_modified'] is False
    assert row['source_timestamps_changed'] is False
    assert status['complete'] and status['inflight_calls']==0 and status['recorded_calls']==1


def test_observer_rethrows_identical_exception_after_one_original_call(observer_case):
    c=observer_case;error=ValueError('explicit original refusal');calls=[]
    def original(node,context,trajectory,sample,reference_domain):
        calls.append(True);raise error
    x=c.make(original)
    with pytest.raises(ValueError) as caught:x.observed(**x.inputs)
    assert caught.value is error and calls==[True]
    row=x.read(1);assert row['same_exception_rethrown'] and not row['accepted']
    assert row['reason']==str(error) and x.audit.status()['rejected_calls']==1
    assert x.audit.status()['complete']


@pytest.mark.parametrize('kind', ('nonstamp','stamp'))
def test_observer_distinguishes_input_change_from_timestamp_change_without_rewriting_it(observer_case,kind):
    c=observer_case;result=NS(positions=[0.]*6,velocities=[0.]*6,accelerations=[0.]*6)
    def original(node,context,trajectory,sample,reference_domain):
        sample['note' if kind=='nonstamp' else 'sdk_stamp_ns']='changed' if kind=='nonstamp' else 124
        return result
    x=c.make(original);assert x.observed(**x.inputs) is result
    row=x.read(1);assert row['sample_modified'] is True
    assert row['source_timestamps_changed'] is (kind=='stamp')


@pytest.mark.parametrize('stage', ('before','after','hold'))
def test_diagnostic_failure_cannot_replace_a_real_return_but_prevents_complete_audit(observer_case,monkeypatch,stage):
    c=observer_case;result=NS(positions=[0.]*6,velocities=[0.]*6,accelerations=[0.]*6);calls=[]
    def original(node,context,trajectory,sample,reference_domain):calls.append(True);return result
    x=c.make(original);snapshot=c.m._snapshot;seen=[]
    if stage=='hold':
        monkeypatch.setattr(c.m,'_hold',lambda value:(_ for _ in ()).throw(RuntimeError('hold snapshot')))
    else:
        def failing_snapshot(args):
            seen.append(True)
            if (stage=='before' and len(seen)==1) or (stage=='after' and len(seen)==2):raise RuntimeError(stage+' snapshot')
            return snapshot(args)
        monkeypatch.setattr(c.m,'_snapshot',failing_snapshot)
    assert x.observed(**x.inputs) is result and calls==[True]
    assert x.audit.status()['audit_error'] is True and x.audit.status()['complete'] is False


def test_record_write_failure_does_not_replace_an_original_exception(observer_case,monkeypatch):
    c=observer_case;error=LookupError('original refusal');calls=[]
    def original(node,context,trajectory,sample,reference_domain):calls.append(True);raise error
    x=c.make(original)
    monkeypatch.setattr(c.m,'write_new',lambda *a:(_ for _ in ()).throw(OSError('injected audit disk failure')))
    with pytest.raises(LookupError) as caught:x.observed(**x.inputs)
    assert caught.value is error and calls==[True]
    status=x.audit.status();assert status['audit_error'] and not status['complete'] and status['recorded_calls']==0


def test_inflight_call_is_not_complete_and_out_of_order_returns_are_all_sealed(observer_case):
    c=observer_case;entered=threading.Event();release=threading.Event();returns=[];errors=[]
    result=NS(positions=[0.]*6,velocities=[0.]*6,accelerations=[0.]*6)
    def original(node,context,trajectory,sample,reference_domain):
        if threading.current_thread().name=='explicit-delayed-callee':
            entered.set()
            if not release.wait(3):raise RuntimeError('test release was not delivered')
        return result
    x=c.make(original)
    def call():
        try:returns.append(x.observed(**x.inputs))
        except BaseException as exc:errors.append(exc)
    thread=threading.Thread(target=call,name='explicit-delayed-callee');thread.start()
    try:
        assert entered.wait(3)
        assert x.observed(**x.inputs) is result
        status=x.audit.status()
        assert status['calls_seen']==2 and status['completed_calls']==1 and status['inflight_calls']==1
        assert status['recorded_calls']==1 and status['complete'] is False
    finally:
        release.set();thread.join(4)
    assert not thread.is_alive() and not errors and returns==[result]
    status=x.audit.status();assert status['complete'] and status['recorded_calls']==2 and status['inflight_calls']==0
    assert x.read(1)['call_sequence']==1 and x.read(2)['call_sequence']==2


def test_bounded_record_overflow_never_suppresses_the_real_callee(observer_case,monkeypatch):
    c=observer_case;calls=[];result=NS(positions=[0.]*6,velocities=[0.]*6,accelerations=[0.]*6)
    monkeypatch.setattr(c.m,'MAX_CALL_RECORDS',1)
    def original(node,context,trajectory,sample,reference_domain):calls.append(True);return result
    x=c.make(original)
    assert x.observed(**x.inputs) is result and x.observed(**x.inputs) is result
    status=x.audit.status();assert calls==[True,True] and status['overflow'] is True
    assert status['recorded_calls']==1 and status['completed_calls']==2 and not status['complete']
