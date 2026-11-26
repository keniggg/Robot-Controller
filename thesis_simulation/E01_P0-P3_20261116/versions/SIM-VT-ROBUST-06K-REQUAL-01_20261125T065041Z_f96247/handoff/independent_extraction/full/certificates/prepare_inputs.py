"""Pin specific predecessor source files; populate self-contained numeric data without an SDK."""
import csv,hashlib,io,json,shutil,sys
from functools import lru_cache
from pathlib import Path
import numpy as np
OUT=Path(__file__).resolve().parent;V=OUT.parent.parent
versions={"A":"06A_20261124T040129Z_2b6c20","C":"06C_20261124T051440Z_5bc589","D":"06D_20261124T054956Z_b5ca3c","E":"06E_20261124T065303Z_32d678","F":"06F_20261124T085611Z_3fe88f","J":"06J_20261125T030413Z_2aa19c","02":"06K-PREBUILD-02_20261125T045822Z_a27c29","P":"06-PREP_20261124T033231Z_7b6315"}
ROOTS={k:V/("SIM-VT-ROBUST-"+v) for k,v in versions.items()}
S=OUT/"inputs";IDX={}
def H(p):return hashlib.sha256(p.read_bytes()).hexdigest()
@lru_cache(None)
def index(root):
    return {p.removeprefix("./") if hasattr(p,"removeprefix") else (p[2:] if p.startswith("./") else p):h
            for h,p in [l.split("  ",1) for l in (root/"SHA256SUMS").read_text().splitlines() if "  " in l]}
def use(key,rel,dest=None,copy=True):
    root=ROOTS[key];p=root/rel;h=H(p)
    if h!=index(root)[rel]: raise ValueError(("SOURCE_MISMATCH",rel))
    IDX[str(p.relative_to(V))]={"path":str(p),"sha256":h,"bytes":p.stat().st_size,"parent":root.name}
    if copy:
        d=S/(dest or (key+"/"+rel));d.parent.mkdir(parents=True,exist_ok=True)
        if not d.is_file():shutil.copy2(p,d)
        assert H(d)==h
    return p
def put(p,d):
    p.parent.mkdir(parents=True,exist_ok=True)
    with p.open("x") as f:json.dump(d,f,ensure_ascii=False,indent=2,allow_nan=False);f.write("\n")
def main():
    for k,files in {
    "F":("strip5_branch_bound/full_inclusion.json strip5_branch_bound/correlated_real_tree.json strip5_branch_bound/strip5_cells.csv strip5_branch_bound/oracle_build.json strip5_branch_bound/tail_oracle strip5_branch_bound/tail_oracle.cpp strip5_branch_bound/direct_metric_certificate.json strip5_branch_bound/direct_metric.py strip5_branch_bound/parent_source_verification.json implicitfast_error/native_transfer.json implicitfast_error/native_newton_recheck.json roundoff_joint_bounds/joint_coefficient_error.json terminal_invariance/strip5_full_domain.json terminal_invariance/strip5_constraint_map.json terminal_invariance/domain_limits.json crb_analysis/model_abi.json crb_analysis/native_abi_audit.json crb_analysis/trig_abi.json prefix_rebinding/986_inflight.csv prefix_rebinding/final_binding.json native_launcher_06f/initial.bin"),
    "E":("terminal_candidates/shapes.npz terminal_candidates/selected_shape_definition.json interval_branch_bound/model_A.dat interval_branch_bound/generators.json nonlinear_invariance/compiled.json prefix_final_audit/owner_events.csv bench_single_axis/bench_path.npz terminal_candidates/selected_membership.npz"),
    "C":("geometry_binding/binding.json geometry_binding/pair_interval_separators.csv geometry_binding/local_safe_domain.json geometry_binding/prove_domain.py geometry_binding/geometry_proof.json"),
    "D":("settling_criteria/policy.json nonlinear_invariance/membership.py"),
    "P":("geometry/pair_roster.csv models/stop_bench/scene_contract.json"),
    "J":("certificate_rebinding_matrix.csv"),
    "02":("validators/basis/boundary_criteria.py validators/basis/reference.csv validators/r32_native_replay.py")
    }.items():
        for rel in files.split():use(k,rel)
    z=[np.load(use(k,n,copy=False),allow_pickle=False) for k,n in [("C","interval_transition/finite_states.npz"),("C","interval_transition/finite_enclosures.npz"),("C","interval_transition/inflight_extra.npz"),("D","nonlinear_invariance/extended_graph.npz")]]
    f,box,extra,ext=z
    assert np.array_equal(f["normal"],f["frozen"][:,0,:]) and np.array_equal(extra["source"],f["frozen"][:,-1,:]) and np.array_equal(extra["destination"],ext["states"][:,0,:])
    x=np.concatenate((f["frozen"],ext["states"]),1);b=np.concatenate((box["frozen"],extra["enclosures"][:,None],ext["enclosures"]),1)
    membership=np.load(S/"E/terminal_candidates/selected_membership.npz");refs=f["references"]
    # Exact source arrays are recoverable in the package from this lossless combined graph.
    assert x.shape==(247,448,24) and b.shape==(247,447,8,4)
    with (S/"graph.npz").open("xb") as out:np.savez_compressed(out,x=x,box=b,references=refs,membership_squared_lo=membership["lower"],membership_squared_hi=membership["upper"])
    for d in z:d.close()
    # Validate all numerical proof sources listed by the original directed-enclosure audit;
    # the heavy original sources can be recovered via this per-file hash manifest.
    parents=json.loads((S/"F/strip5_branch_bound/parent_source_verification.json").read_text())
    for q in parents:
        p=V/q["file"];h=H(p);assert h==q["sha256"] and H(V/p.relative_to(V).parts[0]/"SHA256SUMS")==q["parent_manifest_sha256"]
        IDX[str(p.relative_to(V))]=dict(path=str(p),sha256=h,bytes=p.stat().st_size,parent=p.relative_to(V).parts[0])
    for k,p in ROOTS.items():
        if p.exists():IDX[str((p/"SHA256SUMS").relative_to(V))]=dict(path=str(p/"SHA256SUMS"),sha256=H(p/"SHA256SUMS"),bytes=(p/"SHA256SUMS").stat().st_size,parent=p.name)
    put(OUT/"inputs_manifest.json",IDX)
if __name__=="__main__":main()
