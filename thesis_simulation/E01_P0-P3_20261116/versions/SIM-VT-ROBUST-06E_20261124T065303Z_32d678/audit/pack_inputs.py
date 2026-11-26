"""Copy immutable evidence selected for local Windows checksum/array inspection only."""
import csv,fnmatch,hashlib,json,shutil
from collections import defaultdict
from pathlib import Path
R=Path(__file__).resolve().parents[1]; V=R.parent; OUT=R/'audit/portable_inputs'
BASE=json.loads((R/'audit/baseline_terminal_manifest.json').read_text())
def name(short):return next(n for n in BASE['parent_sha256sums'] if n.startswith('SIM-VT-ROBUST-'+short+'_'))
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as stream:
        for b in iter(lambda:stream.read(2**20),b''):h.update(b)
    return h.hexdigest()
def load(p):return json.loads(p.read_bytes())
def parse_manifest(p):
    entries={}
    for line in p.read_text(encoding='utf-8-sig').splitlines():
        digest,item=line.split('  ',1)
        if item.startswith('./'):item=item[2:]
        assert item not in entries and len(digest)==64
        entries[item]=digest
    return entries
catalog={}; registry=defaultdict(dict)
def register(v,rel,expected=None):
    p=V/v/rel
    if not p.is_file() or p.is_symlink():raise ValueError(str(p))
    if rel=='SHA256SUMS':
        digest=sha(p)
        if v in BASE['parent_sha256sums']:assert digest==BASE['parent_sha256sums'][v]
        catalog[v]=parse_manifest(p)
    else:
        if v not in catalog:register(v,'SHA256SUMS')
        digest=catalog[v][rel]
    if expected is not None:assert digest==expected,(v,rel)
    registry[v][rel]=digest
def select(stage,patterns):
    v=name(stage);register(v,'SHA256SUMS')
    for pattern in patterns.split():
        matches=[p for p in catalog[v] if fnmatch.fnmatchcase(p,pattern)]
        if not matches:raise KeyError((stage,pattern))
        for rel in matches:register(v,rel)
def retained(stage):return V/name(stage)
for v in BASE['parent_sha256sums']:register(v,'SHA256SUMS')
select('06-PREP','models/stop_bench/* geometry/fcl_static.cpp geometry/pair_roster.csv geometry/compiled_identity.json geometry/source_hashes.json geometry/joint_limits.csv configs/planning_limit_provenance.json source/stop_owner*.py owner_audit/source_identities.json')
select('06A','controller_integration/boundary.py controller_integration/native_port.py controller_integration/frozen.py admission/first_integration.json local_safe_domain/local_safe_domain_certificate.json local_safe_domain/geometry_proof.json local_safe_domain/local_safe_domain.json bench_trajectory/bench_path_manifest.json bench_trajectory/path_design.py')
select('06B','native_discrete_model/upstream_3.2.3/* native_discrete_model/map.json native_discrete_model/upstream_identity.json native_discrete_model/源码函数索引.csv initial_state_identity/readback/full_states.npz initial_state_identity/readback/108_slots.csv initial_state_identity/readback/146_slots.csv initial_state_identity/readback/bound_bench_108.json')
select('06C','audit/io06c.py audit/frozen_sources.csv interval_transition/*.py interval_transition/*.npz interval_transition/*.json interval_transition/frozen_abi_x86_64.txt equilibrium/*.json equilibrium/new_initial_108.npy equilibrium/certify_balance.py geometry_binding/* equilibrium_search/bench_path.npz equilibrium_search/urdf_mechanical_command_limits.csv discrete_stability/jacobians.npz discrete_stability/stability.json')
select('06D','audit/primary_sources.csv audit/io06d.py settling_criteria/*.py settling_criteria/policy.json supervisor_integration/*.py prefix_coverage/replay.py prefix_coverage/raw_subcases.jsonl admission/equality_submap_certificate.json nonlinear_invariance/extended_graph.json nonlinear_invariance/finite_kernel.py nonlinear_invariance/common.py nonlinear_invariance/real_enclosure.py nonlinear_invariance/quiet_parameters.npz nonlinear_invariance/quiet_probe_receipt.json nonlinear_invariance/schur_certificates.json wallclock_monitor/timestamps.csv')
for path,digest in BASE['specific_files'].items():register(name('06D'),path,digest)
for entry in load(retained('06-PREP')/'geometry/source_hashes.json'):
    p=Path(entry['path']);parts=p.relative_to(V).parts;register(parts[0],'/'.join(parts[1:]),entry['sha256'])
for path,digest in load(retained('06D')/'settling_criteria/policy.json')['origin_files'].items():
    parts=Path(path).relative_to(V).parts;register(parts[0],'/'.join(parts[1:]),digest)
# Full source archives can reference parent packages; copy only explicitly selected individual files.
rows=[]
for v in sorted(registry):
    root=V/v
    for rel,digest in sorted(registry[v].items()):
        src=root/rel;dst=OUT/v/rel;assert not dst.is_symlink()
        if src.suffix.lower()=='.zip' or set(Path(rel).parts)&{'thesis_draft','thesis_summary','thesis_figures','handoff','portable_inputs'}:raise ValueError(rel)
        assert sha(src)==digest,(v,rel)
        if not dst.exists():
            dst.parent.mkdir(parents=True,exist_ok=True)
            with src.open('rb') as a,dst.open('xb') as b:shutil.copyfileobj(a,b,2**20)
        assert sha(dst)==digest
        rows.append({'version':v,'relative_original':rel,'transfer_path':dst.relative_to(R).as_posix(),'bytes':dst.stat().st_size,'sha256':digest,'parent_manifest_sha256':registry[v]['SHA256SUMS'],'parent_lookup':'self manifest digest' if rel=='SHA256SUMS' else 'matched original parent SHA256SUMS'})
with (R/'audit/portable_inputs.csv').open('w',encoding='utf-8-sig',newline='') as f:
    out=csv.DictWriter(f,fieldnames=list(rows[0]));out.writeheader();out.writerows(rows)
files={r['transfer_path'] for r in rows};actual={p.relative_to(R).as_posix() for p in OUT.rglob('*') if p.is_file()};assert actual==files
receipt={'files':len(rows),'bytes':sum(r['bytes'] for r in rows),'versions':{v:len(r) for v,r in registry.items()},'transfer_manifest_sha256':sha(R/'audit/portable_inputs.csv'),'scope':'Portable source-identity, equation and stored-array inspection. Historical Linux numerical tools need their original binary and environment for recomputation. No execution or motion authorized. No parent ZIP and no manuscript stored.','additional_ancestor_manifest_binding':'Direct predecessor manifests use hashes in the 06E baseline; other manifests have local computed SHA256 and each requested ancestor file additionally matches its digest pinned by the sealed PREP geometry/source_hashes or 06D settling policy.'}
(R/'audit/portable_inputs_receipt.json').write_text(json.dumps(receipt,indent=2,ensure_ascii=False)+'\n')
print(json.dumps({'files':receipt['files'],'bytes':receipt['bytes'],'versions':len(registry)}))
