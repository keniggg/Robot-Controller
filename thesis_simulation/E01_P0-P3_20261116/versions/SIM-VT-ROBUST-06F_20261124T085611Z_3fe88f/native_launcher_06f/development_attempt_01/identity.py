"""Immutable current-version executable linkage plus unchanged simulation evidence."""
from common import *
def derive():
    frozen=read(src(E,'bench_single_axis/preflight_receipt.json'))['identities'];model=src(P,'models/stop_bench/model.xml')
    scene=read(src(P,'models/stop_bench/scene_contract.json'))
    for name,h in scene['asset_sha256'].items():
        if sha(src(P,'models/stop_bench/assets/'+name))!=h:raise ValueError('asset_modified')
    b=read(N/'build_receipt.json');rt=read(src(C,'geometry_binding/binding.json'))
    for f,h in b['linked_libraries'].items():
        if sha(f)!=h:raise ValueError('native_dependency_changed:'+f)
    if b['library_sha256']!=sha(LIB) or b['object_sha256']!=sha(N/'readonly.so') or b['source_sha256']!=sha(N/'readonly.cpp'):raise ValueError('native_binary_or_source')
    if sha(N/'shapes.bin')!=b['shapes_sha256'] or sha(src(P,'geometry/fcl_bench_static'))!=b['fcl_binary_sha256']:raise ValueError('fcl_backend_hash')
    if sha(Path(b['compiler']))!=b['compiler_sha256'] or any(sha(MJ/h)!=s for h,s in b['headers'].items()):raise ValueError('build_identity')
    original={k:sha(src(P,'source/'+k)) for k in ['stop_owner.py','stop_owner_adapter.py']}
    current_controller=join_hash(dict(**original,native_backend=sha(N/'readonly.so'),launcher=sha(N/'launcher.py'),state_reader=sha(N/'backend.py'),ownership=sha(N/'ownership.py')))
    current_watcher=join_hash(dict(monitor=sha(W/'monitor.py'),freshness=sha(W/'bench_clock.py'),parent_watchdog=sha(src(E,'wallclock_watchdog/fail_closed.py')),policy=sha(src(E,'wallclock_watchdog/policy.json'))))
    ids=dict(model_hash=sha(model),scene_hash=sha(src(P,'models/stop_bench/scene_contract.json')),initial_state_hash=sha(N/'initial.bin'),
       equilibrium_hash=sha(src(C,'equilibrium/bound_candidate.json')),local_domain_hash=sha(src(C,'geometry_binding/local_safe_domain.json')),
       terminal_set_hash=sha(src(E,'terminal_candidates/selected_shape_definition.json')),bench_path_hash=sha(src(E,'bench_single_axis/bench_path.npz')),
       controller_hash=current_controller,stop_owner_hash=original['stop_owner.py'],watchdog_hash=current_watcher)
    for key in set(ids)-{'controller_hash','watchdog_hash'}:
        if ids[key]!=frozen[key]:raise ValueError('source_06E_mismatch:'+key)
    return dict(identities=ids,predecessor_identities=frozen,build_receipt=sha(N/'build_receipt.json'),ABI_sha256=b['library_sha256'],
       identity_logic=sha(N/'identity.py'),io_source=sha(N/'common.py'),native_fcl_sha256=b['fcl_binary_sha256'],fcl_roster=sha(src(P,'geometry/pair_roster.csv')),
       native_library=sha(N/'readonly.so'),project=ROOT.name,component_selection='current 06F reader/owner/monitor; no 06A port or registry',physical_defaults={'integration_enabled':False,'native_steps':0,'actuator_dispatch':0,'hardware':0})
def check(request):
    from pins import ROOT_RECEIPT_SHA
    if sha(N/'identity_receipt.json')!=ROOT_RECEIPT_SHA:raise ValueError('PIN_CHANGED')
    frozen=read(N/'identity_receipt.json')
    actual=derive()
    if actual!=frozen:raise ValueError('CURRENT_BYTES_MISMATCH')
    given=request.get('identities',{})
    if set(given)!=set(frozen['identities']):raise ValueError('INCOMPLETE_IDENTITIES')
    for k,h in frozen['identities'].items():
        if given[k]!=h:raise ValueError('IDENTITY_MISMATCH:'+k)
    if request.get('ABI_sha256')!=frozen['ABI_sha256'] or request.get('native_library')!=frozen['native_library']:raise ValueError('ABI_MISMATCH')
    if request.get('project')!=ROOT.name:raise ValueError('CONTEXT_OR_PATH')
    return frozen
