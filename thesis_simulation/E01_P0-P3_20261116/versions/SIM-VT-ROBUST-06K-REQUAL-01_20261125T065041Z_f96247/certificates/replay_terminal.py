"""Re-evaluate checked real Taylor coefficients and directed bounds; no MuJoCo linkage."""
import argparse,csv,hashlib,importlib.util,json,math,os,shutil,subprocess
from fractions import Fraction
from pathlib import Path
import mpmath as mp
import numpy as np
O=Path(__file__).resolve().parent;S=O/"inputs";F=S/"F";E=S/"E"
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def rd(p):return json.loads(p.read_text())
def save(p,obj):p.write_text(json.dumps(obj,allow_nan=False,indent=2)+"\n")
def load(path,name):
    spec=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m
def run(out):
    out.mkdir(parents=True,exist_ok=False)
    tree=[r for r in rd(F/"strip5_branch_bound/correlated_real_tree.json") if r["radius_den"]==32]
    oldcells=list(csv.DictReader((F/"strip5_branch_bound/strip5_cells.csv").open(encoding="utf-8-sig")))
    cells=[r for r in oldcells if int(r["radius_den"])==32]; oldmap={r["id"]:r for r in cells}
    assert len(tree)==len(cells)==63
    oracle=F/"strip5_branch_bound/tail_oracle";model=E/"interval_branch_bound/model_A.dat";ident=rd(F/"strip5_branch_bound/oracle_build.json")
    assert sha(oracle)==ident["binary_sha256"] and sha(model)==ident["model_sha256"]
    deps=subprocess.check_output(["readelf","-d",oracle],text=True)
    libs=[line for line in deps.splitlines() if "(NEEDED)" in line]
    assert all("libmujoco" not in r for r in libs)
    q="".join("{} {} {} {} {} {}\n".format(*t["common"],1/32,t["secondary_generator"],*t["secondary"]) for t in tree)
    prog=subprocess.run([str(oracle),str(model)],input=q,text=True,stdout=subprocess.PIPE,stderr=subprocess.PIPE,timeout=180,check=True)
    actual=(prog.stdout).splitlines();assert len(actual)==len(tree)
    records=[]
    tr=rd(F/"implicitfast_error/native_transfer.json");metric=rd(F/"strip5_branch_bound/direct_metric_certificate.json")
    vec_P=Fraction(tr["final_upper"]["terminal_P"]); vec_W=Fraction(tr["final_upper"]["Schur_W"]);radius=Fraction(1,32)
    shape=np.load(E/"terminal_candidates/shapes.npz")
    dm=load(F/"strip5_branch_bound/direct_metric.py","original_direct_metric")
    mp.iv.dps=80;iv=mp.iv
    cv=lambda a:iv.matrix([[dm.n(v) for v in row] for row in a])
    P=cv(shape["A_P"]);W=cv(shape["A_W"]);d=list(map(dm.n,shape["D"]));A=cv(shape["A"])
    L=iv.matrix([[A[i,j]*d[j]/d[i] for j in range(24)] for i in range(24)]);G=L.T*P
    rho=dm.n(shape["A_rho"]);H=rho*rho*P-G*L;block=iv.matrix(48)
    for i in range(24):
        for j in range(24):
            block[i,j]=H[i,j];block[i,j+24]=-G[i,j];block[i+24,j]=-G[j,i];block[i+24,j+24]=W[i,j]-P[i,j]
    piv={"P":dm.pivots(P),"W":dm.pivots(W),"contraction24":dm.pivots((iv.mpf(9926)/10000)**2*P-G*L),"schur48":dm.pivots(block)}
    assert piv["contraction24"]==metric["contraction_24_positive_pivots"] and piv["schur48"]==metric["schur_48_positive_pivots"]
    sh={"center":shape["center"].tolist(),"scale":shape["D"].tolist(),"P":shape["A_P"].tolist(),"state_order":["q_1..8","v_1..8","constrained_acceleration_warm_1..8"],"row_fiber":"replace center[0] by last accepted reference yaw"}
    save(out/"terminal_shape.json",sh)
    # Rerun the historical verified componentwise norm using exact rational squares.
    def upper_residual(v):
        p=shape["A_P"]; qq=[Fraction(y) for y in v]
        return sum(abs(Fraction(float(p[i,j])))*qq[i]*qq[j] for i in range(24) for j in range(24))
    byid={t["id"]:t for t in tree}
    for line,t in zip(actual,tree):
        w=line.split();assert w[0]=="OK" and len(w)==42
        v=list(map(float,w[1:]));hist=[t["real_cost_W"],*t["normalized_abs_residual"],*t["constrained_acc_abs"],*t["implicit_acc_abs"]]
        assert np.array_equal(np.array(v).view("u8"),np.array(hist).view("u8")),t["id"]
        assert upper_residual(v[1:25])<=Fraction(t["direct_residual_P"])**2
        r=oldmap[t["id"]];src_cost=byid[r["effective_real_bound_id"]]["real_cost_W"]
        src_resid=byid[r["effective_direct_bound_id"]]["direct_residual_P"]
        cost=Fraction(src_cost); budget=Fraction(float(r["total_W_squared"]))
        slack=budget-cost-vec_W**2
        assert slack>=0 and slack**2>=4*cost*vec_W**2 and budget<=(1-Fraction(metric["rho_schur"])**2)*radius**2
        successor=Fraction(9926,10000)*radius+Fraction(src_resid)+vec_P
        assert successor<=Fraction(float(r["direct_successor_P_norm_upper"]))<radius
        records.append({"id":t["id"],"parent":t["parent"],"region":[t["common"],t["secondary"]],"children":t.get("children",[]),
            "axis":0 if t.get("cut_axis")==0 else 1,"cut":t.get("cut_at"),"cost_W_upper":src_cost,"residual_P_upper":src_resid})
    # Filter the frozen three-radius table to the requested radius without altering row contents.
    by=out/"strip5_branch_bound";by.mkdir()
    save(by/"correlated_real_tree.json",tree)
    with (by/"strip5_cells.csv").open("w",newline="") as f: wr=csv.DictWriter(f,fieldnames=cells[0].keys());wr.writeheader();wr.writerows(cells)
    for rel in ("strip5_branch_bound/direct_metric_certificate.json","strip5_branch_bound/oracle_build.json",
                "implicitfast_error/native_transfer.json","roundoff_joint_bounds/joint_coefficient_error.json","terminal_invariance/strip5_full_domain.json"):
        p=out/rel;p.parent.mkdir(exist_ok=True);shutil.copy2(F/rel,p)
    full=rd(F/"strip5_branch_bound/full_inclusion.json");full["radii"]=[r for r in full["radii"] if r["radius_den"]==32]
    full["closed_cells_sha256"]=sha(by/"strip5_cells.csv");full["real_cells_sha256"]=sha(by/"correlated_real_tree.json")
    save(by/"full_inclusion.json",full)
    kernel=dict(scope="strip5_native_full_warmstart",radius_den=32,rho_schur=metric["rho_schur"],direct_gain="9926/10000",
                roundoff_W=tr["final_upper"]["Schur_W"],roundoff_P=tr["final_upper"]["terminal_P"],
                dependencies={k:sha(p) for k,p in {"oracle_binary":oracle,"coefficient_bounds":out/"roundoff_joint_bounds/joint_coefficient_error.json",
                "native_fp_transfer":out/"implicitfast_error/native_transfer.json","direct_metric":by/"direct_metric_certificate.json",
                "strip5_domain":out/"terminal_invariance/strip5_full_domain.json"}.items()})
    save(out/"terminal_kernel.json",kernel)
    save(out/"terminal.json",dict(kernel_sha256=sha(out/"terminal_kernel.json"),shape_sha256=sha(out/"terminal_shape.json"),nodes=records,root=records[0]["id"]))
    replay=load(S/"02/validators/r32_native_replay.py","r32_replay");valid=replay.run(out,sha(model),sha(oracle))
    root=oldmap[tree[0]["id"]]
    save(out/"numeric_receipt.json",dict(real_oracle_rows=len(actual),compared_f64_per_row=41,all_equal_bits=True,
        positive_pivots=piv,scalar_cover=valid,root_successor_upper=float(root["direct_successor_P_norm_upper"]),
        strict_slack=float(root["direct_slack_norm"]),native_transfer_bounds=tr["final_upper"],oracle_needed=libs,
        oracle_data_sha256=sha(model),previous_model_digest_type="numerical Taylor .dat, distinct from MJB and XML",
        model_binding="separate identity_receipt.json required",physical_steps=0,oracle_stdout_sha256=hashlib.sha256(prog.stdout.encode()).hexdigest()))
    (out/"oracle_stdout.txt").write_text(prog.stdout)
if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--out",type=Path,required=True);run(p.parse_args().out)
