"""Copy authenticated evidence and model files for Windows offline review."""
import shutil
from common import *
records={}
def install(p,logical,expected):
    assert digest(p)==expected
    dst=ROOT/'audit'/'originals'/logical
    if logical in records:
        assert records[logical]['sha256']==expected
        return
    dst.parent.mkdir(parents=True,exist_ok=True)
    with p.open('rb') as src,dst.open('xb') as out:shutil.copyfileobj(src,out)
    assert digest(dst)==expected
    records[logical]=dict(original=logical,copy=dst.relative_to(ROOT).as_posix(),bytes=dst.stat().st_size,sha256=expected)
for r in rows(source('E','audit/portable_inputs.csv')):
    install(source('E',r['transfer_path']),r['version']+'/'+r['relative_original'],r['sha256'])
def add_parent(k,r):
    p=PARENTS[k]/r
    if r!='SHA256SUMS':p=source(k,r)
    install(p,p.relative_to(VERS).as_posix(),digest(p))
for k in PARENTS:add_parent(k,'SHA256SUMS')
for path in entries('E'):
    if path.split('/')[0] in ('nonlinear_invariance','terminal_candidates','interval_branch_bound','prefix_final_audit','controller_integration','wallclock_watchdog','bench_single_axis','admission') or path in ('audit/baseline_terminal_manifest.json','audit/portable_inputs.csv','audit/portable_inputs_receipt.json','audit/seal.py','audit/portable_verify.py'):
        add_parent('E',path)
for path in entries('B'):
    if path.startswith('native_discrete_model/upstream_3.2.3/'):add_parent('B',path)
for r in get(ROOT/'strip5_branch_bound/parent_source_verification.json'):
    k=next(k for k,p in PARENTS.items() if r['file'].split('/')[0]==p.name)
    add_parent(k,r['file'].split('/',1)[1])
for k,seq in {'C':['geometry_binding/binding.json','geometry_binding/geometry_proof.json','geometry_binding/local_safe_domain.json','equilibrium/bound_candidate.json','equilibrium/root_certificate.json','interval_transition/static_map.py','interval_transition/new_edges.json'],'D':['settling_criteria/policy.json','nonlinear_invariance/extended_graph.npz']}.items():
    for r in seq:add_parent(k,r)
build=get(ROOT/'native_launcher_06f/build_receipt.json');lib=Path(build['library'])
install(lib,'runtime/mujoco/'+lib.name,build['library_sha256'])
for rel,h in build['headers'].items():install(lib.parent/rel,'runtime/mujoco/'+rel,h)
for r in get(ROOT/'crb_analysis/native_abi_audit.json')['GOT'].values():
    install(Path(r['module']),'runtime/glibc/'+Path(r['module']).name,r['sha'])
# Verifier has no dependencies on Ubuntu, ROS or any model runtime.
q=source('E','audit/portable_verify.py');shutil.copyfile(q,ROOT/'audit/portable_verify.py')
table('audit/originals_index.csv',list(records.values()))
put('audit/originals_receipt.json',dict(files=len(records),bytes=sum(x['bytes'] for x in records.values()),index=digest(ROOT/'audit/originals_index.csv'),linux_runtime='archived for identity verification; Windows static audit only'))
