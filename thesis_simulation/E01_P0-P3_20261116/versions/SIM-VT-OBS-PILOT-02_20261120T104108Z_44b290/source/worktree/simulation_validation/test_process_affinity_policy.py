"""Finite policy/ownership tests; hardware and real physical stepping excluded."""
import json
import os
from pathlib import Path
import subprocess
import sys
import threading

import pytest
from simulation_validation import process_affinity as module
from simulation_validation.evidence import reference

BUDGET=list(range(4,12))
EXPECTED=dict(physics=[4,5],graph=[6,7,8,9],prediction=[10,11])


@pytest.fixture
def activation(tmp_path,monkeypatch):
    def make(*,fake_namespace=True):
        source=tmp_path/'process_affinity.py';source.write_bytes(Path(module.__file__).read_bytes())
        monkeypatch.setattr(module,'SOURCE_FILE',source)
        record=module.record_for_current_runtime(BUDGET)
        record_path=tmp_path/'role_affinity_record.json';manifest_path=tmp_path/'manifest.json'
        def save():
            record_path.write_text(json.dumps(record))
            binding=reference(record_path)
            manifest=dict(canonical_source_sha256={str(source):reference(source)['sha256'],
                str(record_path):binding['sha256']},**{module.MANIFEST_KEY:binding})
            manifest_path.write_text(json.dumps(manifest))
            return manifest
        save()
        monkeypatch.setenv('INTEGRATED_SOURCE_MANIFEST',str(manifest_path))
        monkeypatch.setenv('INTEGRATED_SANDBOX','1')
        monkeypatch.setenv('SIMULATION_EXPERIMENT_CPU_BUDGET',json.dumps(BUDGET))
        if fake_namespace:
            monkeypatch.setenv('INTEGRATED_HOST_NET_NS','net:[host-unit]')
            old=os.readlink
            monkeypatch.setattr(os,'readlink',lambda path,*a,**k:'net:[private-unit]' if str(path)=='/proc/self/ns/net' else old(path,*a,**k))
        return dict(record=record,path=record_path,manifest=manifest_path,source=source,save=save)
    return make


def test_original_default_partition_and_small_budget_are_unchanged(monkeypatch):
    monkeypatch.delenv('INTEGRATED_SOURCE_MANIFEST',raising=False)
    assert module.selected_policy(BUDGET) is None
    assert module.allocation(BUDGET)==dict(physics=[4,5,6,7],graph=[8,9],prediction=[10,11])
    assert module.allocation([4,6])==dict(physics=[4,6],graph=[4,6],prediction=[4,6])


def test_unselected_manifest_is_default_off(activation):
    data=activation();value=json.loads(data['manifest'].read_bytes());value.pop(module.MANIFEST_KEY)
    data['manifest'].write_text(json.dumps(value));assert module.selected_policy(BUDGET) is None


def test_exact_record_selects_finite_partition(activation):
    data=activation();selected=module.selected_policy(BUDGET)
    assert selected['record']['allocation']==EXPECTED
    assert selected['reference']==reference(data['path'])


def test_partition_is_generic_for_noncontiguous_eight_cpu_budget():
    assert module.contrast_allocation([0,2,4,6,8,10,12,14])==dict(
        physics=[0,2],graph=[4,6,8,10],prediction=[12,14])


def test_runtime_budget_must_match_frozen_record(activation):
    activation()
    with pytest.raises(ValueError,match='budget'):module.selected_policy(list(range(8)))


@pytest.mark.parametrize('cpus',[[],[4],[4,5,6,7,8,9,10],list(range(9)),[4,4,5,6,7,8,9,10],[True,5,6,7,8,9,10,11],[-1,5,6,7,8,9,10,11]])
def test_contrast_requires_exact_valid_eight_cpus(cpus):
    with pytest.raises(ValueError):module.contrast_allocation(cpus)


@pytest.mark.parametrize('field,value',[
    ('schema',True),('schema',2),('kind','other'),('policy','other'),
    ('max_threads',257),('max_passes',4),('hardware_connected',True),
    ('production_files_modified',True),('cpu_budget',[0,1,2,3,4,5,6,7]),
    ('allocation',dict(physics=[4,5],graph=[6,7,8,12],prediction=[10,11])),
    ('allocation',dict(physics=[4,5],graph=[6,7,8,9],prediction=[10,11],extra=[4])),
    ('source_files',{}),('extra',False)])
def test_changed_or_unsupported_record_stops_before_affinity(activation,monkeypatch,field,value):
    data=activation();data['record'][field]=value;data['save']()
    calls=[];monkeypatch.setattr(os,'sched_setaffinity',lambda *args:calls.append(args))
    with pytest.raises((ValueError,TypeError)):module.selected_policy(BUDGET)
    assert calls==[]


@pytest.mark.parametrize('case',['record_unbound','source_unbound','source_changed','record_changed','host_namespace','not_isolated','null_selector'])
def test_source_record_and_private_namespace_are_required(activation,monkeypatch,case):
    data=activation();manifest=json.loads(data['manifest'].read_bytes())
    if case=='record_unbound':manifest['canonical_source_sha256'].pop(str(data['path']))
    elif case=='source_unbound':manifest['canonical_source_sha256'].pop(str(data['source']))
    elif case=='source_changed':data['source'].write_bytes(data['source'].read_bytes()+b'\n# mutation\n')
    elif case=='record_changed':data['path'].write_text(data['path'].read_text()+' ')
    elif case=='host_namespace':monkeypatch.setenv('INTEGRATED_HOST_NET_NS','net:[private-unit]')
    elif case=='not_isolated':monkeypatch.setenv('INTEGRATED_SANDBOX','0')
    elif case=='null_selector':manifest[module.MANIFEST_KEY]=None
    data['manifest'].write_text(json.dumps(manifest))
    with pytest.raises((ValueError,TypeError)):module.selected_policy(BUDGET)


def mocked_affinities(monkeypatch,inventory,cpus=None):
    affinity={101:list(BUDGET),102:[8,9]}
    if cpus:affinity.update(cpus)
    calls=[];iterator=iter(inventory)
    monkeypatch.setattr(module,'_thread_ids',lambda:next(iterator))
    monkeypatch.setattr(os,'sched_getaffinity',lambda tid:set(affinity[101 if tid==0 else tid]))
    def set_affinity(tid,selected):
        calls.append((tid,list(selected)));affinity[101 if tid==0 else tid]=list(selected)
    monkeypatch.setattr(os,'sched_setaffinity',set_affinity)
    return affinity,calls


@pytest.mark.parametrize('role',['physics','graph','prediction'])
def test_every_existing_thread_is_bound_and_receipt_proves_actual_selection(activation,monkeypatch,tmp_path,role):
    activation();affinity,calls=mocked_affinities(monkeypatch,[[101,102],[101,102]])
    module.apply_role(role,tmp_path)
    assert calls==[(101,EXPECTED[role]),(102,EXPECTED[role])]
    receipt=json.loads((tmp_path/'cpu_affinity.json').read_bytes())
    assert receipt['actual']==receipt['allocation'][role]==EXPECTED[role]
    assert receipt['allocation_policy']==module.POLICY
    assert receipt['thread_binding']['all_existing_threads_verified'] is True
    assert len(receipt['thread_binding']['threads'])==2


def test_newly_enumerated_thread_is_bound_in_finite_second_pass(monkeypatch):
    affinity,calls=mocked_affinities(monkeypatch,[[101,102],[101,102,103],[101,102,103],[101,102,103]],{103:BUDGET})
    proof=module._bind_existing_threads(EXPECTED['graph'],BUDGET)
    assert proof['passes']==2 and all(affinity[tid]==EXPECTED['graph'] for tid in affinity)
    assert (103,EXPECTED['graph']) in calls


def test_thread_outside_budget_rejects_before_any_change(monkeypatch):
    affinity,calls=mocked_affinities(monkeypatch,[[101,102]],{102:[0,8]})
    with pytest.raises(ValueError,match='escapes'):module._bind_existing_threads(EXPECTED['graph'],BUDGET)
    assert calls==[]


def test_unstable_inventory_rejects_without_success_proof(monkeypatch):
    inventories=[[101,102],[101],[101,102],[101],[101,102],[101]]
    mocked_affinities(monkeypatch,inventories)
    with pytest.raises(RuntimeError,match='stabilize'):module._bind_existing_threads(EXPECTED['graph'],BUDGET)


def test_affinity_system_call_failure_is_not_silently_accepted(monkeypatch):
    mocked_affinities(monkeypatch,[[101,102]])
    def denied(*args):raise PermissionError('explicit syscall failure')
    monkeypatch.setattr(os,'sched_setaffinity',denied)
    with pytest.raises(PermissionError,match='explicit syscall failure'):module._bind_existing_threads(EXPECTED['graph'],BUDGET)


def test_thread_inventory_bound_is_enforced(monkeypatch):
    from types import SimpleNamespace
    monkeypatch.setattr(module,'Path',lambda _:SimpleNamespace(iterdir=lambda:[SimpleNamespace(name=str(i)) for i in range(257)]))
    with pytest.raises(ValueError,match='bounded'):module._thread_ids()


def test_initial_inherited_affinity_outside_budget_stops_before_write(activation,monkeypatch,tmp_path):
    activation();affinity,calls=mocked_affinities(monkeypatch,[],{101:[0,4]})
    with pytest.raises(ValueError,match='inherited CPUs'):module.apply_role('graph',tmp_path)
    assert calls==[] and not (tmp_path/'cpu_affinity.json').exists()


def test_default_apply_preserves_legacy_main_thread_behavior(activation,monkeypatch,tmp_path):
    data=activation();manifest=json.loads(data['manifest'].read_bytes());manifest.pop(module.MANIFEST_KEY)
    data['manifest'].write_text(json.dumps(manifest))
    affinity,calls=mocked_affinities(monkeypatch,[])
    module.apply_role('graph',tmp_path)
    assert calls==[(0,[8,9])] and affinity[102]==[8,9]
    receipt=json.loads((tmp_path/'cpu_affinity.json').read_bytes())
    assert 'policy_record' not in receipt and 'thread_binding' not in receipt


def test_kernel_inheritance_for_new_thread_and_exec_child_in_real_isolate(activation,tmp_path):
    if (os.environ.get('INTEGRATED_SANDBOX')!='1'
            or not os.environ.get('INTEGRATED_HOST_NET_NS')
            or os.environ.get('INTEGRATED_HOST_NET_NS')==os.readlink('/proc/self/ns/net')):
        pytest.skip('actual kernel isolate required for real affinity inheritance')
    budget=json.loads(os.environ.get('SIMULATION_EXPERIMENT_CPU_BUDGET','[]'))
    if budget!=BUDGET:pytest.skip('this finite fixture binds the declared 4..11 eight-CPU budget')
    existing={int(p.name):os.sched_getaffinity(int(p.name)) for p in Path('/proc/self/task').iterdir()}
    activation(fake_namespace=False)
    try:
        module.apply_role('graph',tmp_path)
        assert all(sorted(os.sched_getaffinity(int(p.name)))==EXPECTED['graph'] for p in Path('/proc/self/task').iterdir())
        seen=[];thread=threading.Thread(target=lambda:seen.append(sorted(os.sched_getaffinity(0))))
        thread.start();thread.join(timeout=5);assert not thread.is_alive() and seen==[EXPECTED['graph']]
        output=subprocess.check_output([sys.executable,'-I','-S','-c','import json,os;print(json.dumps(sorted(os.sched_getaffinity(0))))'],timeout=5,text=True)
        assert json.loads(output)==EXPECTED['graph']
    finally:
        for tid,cpus in existing.items():
            try:os.sched_setaffinity(tid,cpus)
            except ProcessLookupError:pass
