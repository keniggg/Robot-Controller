"""Use only this experiment's explicit CPU budget; never change host services."""
import json
import os
from pathlib import Path
from .evidence import checked_path, reference, write_new

MANIFEST_KEY = 'process_affinity_record'
POLICY = 'physics2_graph4_prediction2_v1'
KIND = 'isolated_role_affinity_record'
SOURCE_FILE = Path(__file__).resolve()
MAX_THREADS = 256
MAX_PASSES = 3


def allocation(cpus):
    if (not cpus or len(cpus)>8 or len(set(cpus))!=len(cpus)
            or any(type(c) is not int or c<0 for c in cpus)):
        raise ValueError('invalid bounded experiment CPU allocation')
    cpus=sorted(cpus)
    if len(cpus)==8:
        return dict(physics=cpus[:4],graph=cpus[4:6],prediction=cpus[6:])
    return {name:list(cpus) for name in ('physics','graph','prediction')}


def contrast_allocation(cpus):
    allocation(cpus)
    if len(cpus)!=8:raise ValueError('role-affinity contrast requires exactly eight CPUs')
    cpus=sorted(cpus)
    return dict(physics=cpus[:2],graph=cpus[2:6],prediction=cpus[6:])


def record_for_current_runtime(cpus):
    """Preparation data only; no affinity or environment mutation."""
    return dict(schema=1,kind=KIND,policy=POLICY,cpu_budget=sorted(cpus),
        allocation=contrast_allocation(cpus),max_threads=MAX_THREADS,max_passes=MAX_PASSES,
        source_files={str(SOURCE_FILE):reference(SOURCE_FILE)['sha256']},
        hardware_connected=False,production_files_modified=False)


def _need(value,message):
    if not value:raise ValueError(message)


def _checked_ref(value):
    _need(isinstance(value,dict) and set(value)=={'path','sha256'},'exact affinity reference required')
    path=Path(value['path'])
    _need(path.is_absolute() and path.resolve(strict=True)==path and path.is_file(),'canonical affinity reference required')
    return checked_path(value)


def selected_policy(cpus):
    name=os.environ.get('INTEGRATED_SOURCE_MANIFEST')
    if name is None:return None
    path=Path(name)
    _need(path.is_absolute() and path.resolve(strict=True)==path,'canonical affinity manifest required')
    _need(path.stat().st_size<=16*1024**2,'bounded affinity manifest required')
    manifest=json.loads(path.read_bytes())
    if MANIFEST_KEY not in manifest:return None
    selected=manifest[MANIFEST_KEY]
    _need(os.environ.get('INTEGRATED_SANDBOX')=='1','role affinity requires kernel isolation')
    host=os.environ.get('INTEGRATED_HOST_NET_NS');current=os.readlink('/proc/self/ns/net')
    _need(host and current and host!=current,'role affinity requires private network namespace')
    record_path=_checked_ref(selected)
    _need(record_path.stat().st_size<=16384,'bounded affinity record required')
    record=json.loads(record_path.read_bytes())
    _need(set(record)=={'schema','kind','policy','cpu_budget','allocation','max_threads','max_passes',
        'source_files','hardware_connected','production_files_modified'},'affinity record fields differ')
    _need(type(record['schema']) is int and record['schema']==1 and record['kind']==KIND
        and record['policy']==POLICY and record['hardware_connected'] is False
        and record['production_files_modified'] is False,'unsupported affinity record')
    allocation(record['cpu_budget'])
    _need(isinstance(record['allocation'],dict) and set(record['allocation'])=={'physics','graph','prediction'},
        'affinity role allowlist differs')
    for assigned in record['allocation'].values():allocation(assigned)
    _need(record['cpu_budget']==sorted(cpus) and record['allocation']==contrast_allocation(cpus)
        and type(record['max_threads']) is int and record['max_threads']==MAX_THREADS
        and type(record['max_passes']) is int and record['max_passes']==MAX_PASSES,
        'affinity budget or fixed allocation differs')
    _need(set(record['source_files'])=={str(SOURCE_FILE)},'affinity source allowlist differs')
    canonical=manifest['canonical_source_sha256']
    for item in [selected]+[dict(path=p,sha256=h) for p,h in record['source_files'].items()]:
        _need(canonical.get(item['path'])==item['sha256'],'affinity source not manifest-bound')
        _checked_ref(item)
    return dict(reference=dict(selected),record=record)


def _thread_ids():
    ids=sorted(int(path.name) for path in Path('/proc/self/task').iterdir())
    _need(0<len(ids)<=MAX_THREADS,'bounded process thread inventory required')
    return ids


def _bind_existing_threads(selected,budget):
    """Bind all current threads; future threads/children inherit their owner.

    Before any change, reject an existing thread outside this experiment's
    budget. A bounded rescan catches startup races. No thread outside this
    process and no system service can be addressed here.
    """
    before={};last=[]
    for pass_number in range(MAX_PASSES):
        ids=_thread_ids();observed={}
        for tid in ids:
            try:observed[tid]=sorted(os.sched_getaffinity(tid))
            except ProcessLookupError:continue
            _need(set(observed[tid])<=set(budget),'thread affinity escapes experiment budget')
        for tid,cpus in observed.items():
            before.setdefault(tid,cpus)
            try:os.sched_setaffinity(tid,selected)
            except ProcessLookupError:continue
        final_ids=_thread_ids();last=[];all_selected=True
        for tid in final_ids:
            try:cpus=sorted(os.sched_getaffinity(tid))
            except ProcessLookupError:continue
            _need(set(cpus)<=set(budget),'new thread affinity escapes experiment budget')
            last.append(dict(tid=tid,before=before.get(tid),actual=cpus))
            all_selected=all_selected and cpus==selected
        if all_selected and set(final_ids)==set(ids):
            return dict(passes=pass_number+1,threads=last,
                all_existing_threads_verified=True,future_threads_and_children='kernel affinity inheritance',
                process_external_affinity_changed=False)
    raise RuntimeError('process thread inventory did not stabilize under bounded affinity binding')


def apply_role(role, output):
    if os.environ.get('INTEGRATED_SANDBOX')!='1':
        raise RuntimeError('CPU assignment requires the isolated experiment')
    budget=json.loads(os.environ['SIMULATION_EXPERIMENT_CPU_BUDGET'])
    roles=allocation(budget);policy=selected_policy(budget)
    if policy is not None:roles=policy['record']['allocation']
    before=sorted(os.sched_getaffinity(0))
    if not set(before)<=set(budget):raise ValueError('inherited CPUs escape experiment budget')
    selected=roles[role];threads=None
    if policy is None:
        os.sched_setaffinity(0,selected)
    else:
        threads=_bind_existing_threads(selected,budget)
    actual=sorted(os.sched_getaffinity(0))
    if actual!=selected:raise RuntimeError('experiment role CPU assignment failed')
    receipt=dict(schema=1,role=role,budget=budget,inherited=before,actual=actual,allocation=roles,
        pid=os.getpid(),host_services_changed=False,isolated_role_allocation=len(budget)==8,
        rationale='with eight allotted CPUs reserve two for bounded prediction; four for world/render and two for original graph/perception/native planning')
    if policy is not None:
        receipt.update(policy_record=policy['reference'],allocation_policy=POLICY,thread_binding=threads,
            rationale='finite isolated contrast: two for physical owner/sensor, four for original graph/perception/native planning, two for prediction; no claim of speedup')
    write_new(Path(output)/'cpu_affinity.json',receipt)
