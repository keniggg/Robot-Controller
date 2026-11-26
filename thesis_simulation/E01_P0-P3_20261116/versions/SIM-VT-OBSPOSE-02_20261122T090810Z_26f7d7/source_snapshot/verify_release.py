"""Offline readback for both OBSPOSE-02 payloads. Standard library; never imports the robot platform."""
import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path

RAW="raw/independent_settled/"
STATE=RAW+"physically_settled_initial_state.json"
TRACE=RAW+"trajectory.jsonl"
SETTLE=RAW+"settling_result.json"
LINKS="audit/handoff_parent_links.csv"
PRIOR_TRACE="audit/OBSPOSE01_reference_trajectory.jsonl"
WINDOW_TABLE="geometry/per_step_conditional_projections.csv"
BASE=(PRIOR_TRACE,WINDOW_TABLE,"figures/figure_manifest.json","audit/figure_rebuild.json","results/selected_path_evidence.csv","audit/init/independent_camera_settled/readback.json","audit/init/independent_camera_settled/observed_start.json","results/refinement_window.json","geometry/refinement.json","geometry/refinement_per_step.csv","results/decision.json","results/window_summary.json","results/schemes.csv","results/eligible_A_bounds.json","geometry/eligible_A_bounds.csv","geometry/new_A_frozen.json","geometry/new_A_upper_bound.json","geometry/A_search.csv",STATE,TRACE,SETTLE)

def check(ok,message):
    if not ok:
        raise ValueError(message)

def digest(p):
    h=hashlib.sha256()
    with p.open("rb") as f:
        for buf in iter(lambda:f.read(1048576),b""):
            h.update(buf)
    return h.hexdigest()

def read(p):
    return json.loads(p.read_bytes())

def csv_rows(p):
    with p.open(encoding="utf-8-sig",newline="") as f:
        return list(csv.DictReader(f))

def trace_stats(root):
    fp=root/TRACE
    rows=[json.loads(line) for line in fp.read_bytes().splitlines()]
    result=read(root/SETTLE)
    snapshot=read(root/STATE)
    th=digest(fp)
    check(result["trajectory"]["sha256"]==th==snapshot["source_trajectory"]["sha256"],"raw trajectory source hash")
    check(result["snapshot"]["sha256"]==digest(root/STATE),"state source hash")
    check(rows and [r["step"] for r in rows]==list(range(len(rows))),"nonconsecutive physics steps or missing original zero state")
    steps=len(rows)-1
    end=rows[-1]
    check(steps==result["steps"]==snapshot["source_step"],"settling step count")
    sources={r["source_group_id"] for r in rows}
    check(sources=={snapshot["source_group_id"]},"source-group mismatch")
    check({r["model_sha256"] for r in rows}=={snapshot["model_sha256"]},"model identity mismatch")
    check({r["run_id"] for r in rows}=={snapshot["source_run_id"]},"run identity mismatch")
    check(snapshot["source_run_id"].startswith("SIM-VT-OBSPOSE-02_"),"historical settling counted as new")
    check(all(b["monotonic_ns"]>=a["monotonic_ns"] and math.isclose(b["simulated_seconds"]-a["simulated_seconds"],.002,abs_tol=1e-12) for a,b in zip(rows,rows[1:])),"settling clock")
    active=[r["step"] for r in rows if r["active_support"]]
    check(len(active)==result["active_support_steps"] and (active[0] if active else None)==result["first_active_step"],"active contact count")
    for r in rows:
        if r["active_support"]:
            check(any(c["active"] and c["target_support"] and c["efc_address"]>=0 and c["normal_force_n"]>0 for c in r["support_contacts"]),"active constraint missing")
    stable=0
    for r in rows:
        stable=stable+1 if r["stable_sample"] else 0
        check(stable==r["stable_streak"],"stable streak accounting")
    check(stable==result["terminal_stable_samples"],"terminal stable streak")
    window=result["window"]
    if stable:
        first=steps-stable+1
        check(first==result["stable_window_step_start"]==snapshot["stable_window_step_start"] and steps==result["stable_window_step_end"]==snapshot["stable_window_step_end"],"settling window")
        check(window["sample_boundaries"]==stable and math.isclose(window["duration_s"],end["simulated_seconds"]-rows[first]["simulated_seconds"],abs_tol=1e-12),"window duration")
    check(all(not r["unexpected_pairs"] for r in rows),"unexpected collision in support characterization")
    max_pen=max(r["support_penetration_m"] for r in rows)
    check(math.isclose(max_pen,result["maximum_penetration_m"],abs_tol=1e-12),"max physical support penetration mismatch")
    check(end["target_pos_m"]==result["terminal_observation"]["target_pos_m"] and end["target_quaternion_wxyz"]==result["terminal_observation"]["target_quaternion_wxyz"],"terminal object pose")
    check(math.isclose(snapshot["source_simulated_seconds"],end["simulated_seconds"],abs_tol=1e-12),"final state time")
    return dict(steps=steps,rows=len(rows),step_s=.002,active_steps=len(active),first_active_step=active[0] if active else None,
                stable_samples=stable,window_duration_s=window["duration_s"],source=snapshot["source_group_id"],model_sha256=snapshot["model_sha256"],
                terminal_position_m=end["target_pos_m"],terminal_quaternion_wxyz=end["target_quaternion_wxyz"],max_penetration_m=max_pen,trajectory_sha256=th)

def geometry_stats(root,settlement):
    trace=[json.loads(l) for l in (root/TRACE).read_bytes().splitlines()]
    stable={r["step"]:r for r in trace if r["stable_sample"]}
    bounds=read(root/"results/eligible_A_bounds.json")
    check(bounds["trajectory_sha256"]==settlement["trajectory_sha256"] and bounds["stable_steps"]==len(stable),"geometric evidence source")
    rows=csv_rows(root/"geometry/eligible_A_bounds.csv")
    candidates=csv_rows(root/"geometry/A_search.csv")
    eligible={r["candidate_id"] for r in candidates if all(r[k]=="True" for k in ("stable_A","near_limit","static_clear"))}
    check(eligible==set(bounds["conditioned_on"]),"geometric nomination identity")
    nominated=read(root/"geometry/new_A_frozen.json")
    proof=read(root/"geometry/new_A_upper_bound.json")
    chosen=nominated["candidate_id"]
    check(proof["selected_A_id"]==chosen and chosen in eligible,"nominated A identity")
    recovered={}
    for name in sorted(eligible):
        group=[r for r in rows if r["candidate"]==name]
        check(len(group)==len(stable) and {int(r["step"]) for r in group}==set(stable),"eligible A × stable-step pairing")
        for row in group:
            step=int(row["step"]);u=float(row["U_inside_px2"]);lower=float(row["L_outside_px2"])
            check(math.isclose(u/(u+lower),float(row["B_upper"]),abs_tol=1e-12),"geometric bound arithmetic")
            check(math.isclose(float(row["z_mm"]),stable[step]["target_pos_m"][2]*1000,abs_tol=1e-10),"stable-height pairing")
        values=[float(r["B_upper"]) for r in group]
        terminal=next(float(r["B_upper"]) for r in group if int(r["step"])==max(stable))
        out=dict(min_bound=min(values),max_bound=max(values),terminal_bound=terminal)
        check(all(math.isclose(v,bounds["results"][name][k],abs_tol=1e-12) for k,v in out.items()),"summary of geometric bound")
        recovered[name]=out
        if name==chosen:
            fs=[float(r["A_fraction"]) for r in group]
            check(math.isclose(min(fs),nominated["stable"]["min_fov"],abs_tol=1e-11) and
                  math.isclose(max(fs),nominated["stable"]["max_fov"],abs_tol=1e-11) and
                  math.isclose(terminal,proof["conservative_upper_with_roundoff"],abs_tol=1e-11),"nominated A conditional bound/coverage")
    check(len(rows)==len(eligible)*len(stable),"unaccounted geometric rows")
    return dict(nominated_A=chosen,eligible_A_count=len(eligible),readback_rows=len(rows),max_B_upper=max(v["max_bound"] for v in recovered.values()),
                conditional_bounded_family=recovered)

def window_stats(root,settlement,reference=None):
    report=read(root/"results/window_summary.json")
    check(report["trajectory_sha256"]==settlement["trajectory_sha256"] and report["source_group_id"]==settlement["source"],"window/physical identity")
    now=[json.loads(line) for line in (root/TRACE).read_bytes().splitlines()]
    old_file=reference or root/PRIOR_TRACE
    check(digest(old_file)==report["old_trace_sha256"],"historical trace bytes")
    then=[json.loads(line) for line in old_file.read_bytes().splitlines()]
    fields=["robot_qpos","target_pos_m","target_quaternion_wxyz","simulated_seconds","active_support","support_force_up_n","stable_sample"]
    check(report["exact_replay_fields"]==fields and len(now)==len(then) and now[-1]["source_group_id"]!=then[-1]["source_group_id"],"cross-source identities")
    check(all(a["step"]==b["step"] and all(a[k]==b[k] for k in fields) for a,b in zip(now,then)) and report["distinct_observed_dynamics_profiles"]==1,"parent/new replay profiles")
    check(report["poses_held_as_counterfactual_fk"] is True and report["table"]==WINDOW_TABLE,"window projection scope")
    projections=csv_rows(root/WINDOW_TABLE)
    output={}
    for name,info in report["poses"].items():
        ps=[r for r in projections if r["id"]==name]
        check(len(ps)==len(now) and [int(x["step"]) for x in ps]==report["evaluated_steps"],"projection step IDs")
        for sample,r in zip(now,ps):
            ok=math.isclose(float(r["in_frame_area_px2"])/float(r["full_area_px2"]),float(r["ratio"]),abs_tol=1e-12)
            ok=ok and math.isclose(float(r["z_mm"]),1000*sample["target_pos_m"][2],abs_tol=1e-10) and bool(int(r["stable"]))==sample["stable_sample"]
            check(ok,"projection area, stability or target height")
        for k,rows in [("observed_all",ps),("transient",[r for r in ps if int(r["step"])>0 and not int(r["stable"])]),("stable",[r for r in ps if int(r["stable"])])]:
            s=info[k];f=[float(r["ratio"]) for r in rows]
            count={"n":len(f),"A_in20_24":sum(.20<=x<=.24 for x in f),"A_in21p5_22p5":sum(.215<=x<=.225 for x in f),
                   "B_at_least90":sum(x>=.90 for x in f),"similarity_pass":sum(int(r["strict_similarity"]) for r in rows),
                   "bottom_only_count":sum(int(r["bottom_only"]) for r in rows),"any_unexpected_contacts":sum(int(r["unexpected_static_contacts"])>0 for r in rows)}
            check(all(s[x]==v for x,v in count.items()) and math.isclose(min(f),s["min_ratio"],abs_tol=1e-12) and math.isclose(max(f),s["max_ratio"],abs_tol=1e-12),"projection summary "+name)
        output[name]={"stable_n":info["stable"]["n"],"min_fov":info["stable"]["min_ratio"],"max_fov":info["stable"]["max_ratio"],"matched_states":info["stable"]["similarity_pass"]}
    check(len(projections)==len(now)*len(output),"unaccounted projected poses")
    refined=read(root/"results/refinement_window.json")
    cand=read(root/"geometry/refinement.json")
    check(refined["trajectory_sha256"]==settlement["trajectory_sha256"] and refined["candidate_sha256"]==digest(root/"geometry/refinement.json"),"refined candidate source")
    rs=csv_rows(root/"geometry/refinement_per_step.csv")
    check([int(r["step"]) for r in rs]==[r["step"] for r in now] and all(r["id"]==refined["candidate"]==cand["candidate_id"] for r in rs),"refined row identity")
    stable=[r for r in rs if int(r["stable"])]
    check([int(r["step"]) for r in stable]==[r["step"] for r in now if r["stable_sample"]],"refinement physical window")
    for r,n in zip(rs,now):
        check(math.isclose(float(r["z_mm"]),n["target_pos_m"][2]*1000,abs_tol=1e-10),"refinement physical height")
    rf=[float(r["ratio"]) for r in stable]
    near=sum(all(int(r[k])==1 for k in ("strict_similarity","also_near","within_A")) for r in stable)
    check(math.isclose(min(rf),refined["stable_min"],abs_tol=1e-12) and math.isclose(max(rf),refined["stable_max"],abs_tol=1e-12) and near==refined["n_match_near_stable"],"refined window summary")
    return {"refined_candidate":refined["candidate"],"refined_stable_fov_range":[min(rf),max(rf)],"refined_stable_matching_steps":near,"new_and_parent_sources":2,"observed_dynamics_profiles":1,"matched_independent_trace_rows":len(now),"matched_dynamics_fields":fields,
            "projection_rows":len(projections),"poses":output}

def evidence_paths(root):
    paths=set()
    for row in csv_rows(root/"results/selected_path_evidence.csv"):
        route=row["native_receipt"]
        check(route.startswith("plans/") and ".." not in Path(route).parts,"route path")
        paths.add(route)
        record=read(root/route)
        edge=[e for e in record["edges"] if (e["begin"],e["end"])==(row["begin"],row["end"])]
        check(len(edge)==1,"original MoveIt edge identity")
        ref=edge[0]["native_receipt"]
        native=(Path(route).parent/Path(ref["path"]).name).as_posix()
        check(digest(root/native)==ref["sha256"],"native receipt hash")
        paths.add(native)
    return paths

def route_stats(root):
    evidence_paths(root)
    data={}
    for row in csv_rows(root/"results/selected_path_evidence.csv"):
        route=read(root/row["native_receipt"])
        check(route["planning_only"] and not route["physical_motion_permitted"] and route["physics_steps"]==0,"native check boundary")
        edge=next(e for e in route["edges"] if (e["begin"],e["end"])==(row["begin"],row["end"]))
        actual=edge["accepted"] and all(v["qualified"] for v in edge["bounded_linear_geodesics"])
        check(actual==(row["native_pass"]=="True") and row["planning_only"]=="True","native result")
        if actual:
            for source,field in [("continuous_world_lower_m","continuous_world_mm"),("continuous_self_lower_m","continuous_self_mm")]:
                minimum=min(x[source] for x in edge["bounded_linear_geodesics"])*1000
                check(math.isclose(minimum,float(row[field]),abs_tol=1e-8),"clearance units or route bounds")
        data[row["label"]]={"begin":row["begin"],"end":row["end"],"planning_pass":actual,"world_lower_mm":float(row["continuous_world_mm"]) if actual else None}
    return data

def figure_inputs(root):
    manifest=read(root/"figures/figure_manifest.json")
    check(manifest["includes_raw_camera_images"] is False,"no actual observation trial")
    required={}
    for info in manifest["figures"]:
        for item in (info["artifacts"]["png"],info["numeric_source"],info["plotter"],info["input_generator"]):
            required[item["path"]]=item["sha256"]
        required.update(info["source_files"])
        pdf=info["artifacts"]["pdf"]
        if (root/pdf["path"]).is_file():
            check(digest(root/pdf["path"])==pdf["sha256"],"PDF identity")
    for rel,expected in required.items():
        check(digest(root/rel)==expected,"figure source/PNG identity: "+rel)
    return required

def stats(root,reference=None):
    settlement=trace_stats(root)
    d=read(root/"results/decision.json")
    check(d["planned_only"] is True and d["preparatory_steps"]==settlement["steps"],"execution boundary mismatch")
    counters={k:d[k] for k in ["formal_steps","formal_trials","rgbd_exposures","yolo_forwards","renders","hardware"]}
    check(all(type(v) is int and v==0 for v in counters.values()),"formal counters disagree with registered planning-only scope")
    check(d["formal_M0_M6"]=="HOLD" and d["recommended_scheme"] in ("scheme1","scheme3",None),"decision scope")
    schemes=csv_rows(root/"results/schemes.csv")
    windows=read(root/"results/window_summary.json")
    check(schemes and windows,"missing geometric evidence")
    figure_inputs(root)
    win=window_stats(root,settlement,reference)
    routes=route_stats(root)
    support=read(root/"audit/init/independent_camera_settled/readback.json")
    check(support["passed"] and support["integrated_readback_bit_exact"] and support["new_mj_step_calls"]==0 and support["exposures"]==0,"restored support readback")
    check(digest(root/STATE)==support["original_state"]["sha256"]==d["new_state_identity"] and digest(root/"audit/init/independent_camera_settled/observed_start.json")==support["current"]["sha256"],"restored state source")
    check(len(schemes)==3 and {r["scheme"] for r in schemes}=={"scheme1","scheme2","scheme3"},"three scheme denominator")
    for r in schemes:
        if r["B_id"]:
            ranges=win["refined_stable_fov_range"] if r["B_id"]==win["refined_candidate"] else [win["poses"][r["B_id"]][k] for k in ("min_fov","max_fov")]
            check(math.isclose(float(r["B_min"]),ranges[0],abs_tol=1e-12) and math.isclose(float(r["B_max"]),ranges[1],abs_tol=1e-12),"scheme B stable range")
    if d["recommended_scheme"] is not None:
        choice=next(r for r in schemes if r["scheme"]==d["recommended_scheme"])
        check(choice["B_id"]==d["recommended_B"] and choice["native"]==choice["geometry"]==choice["joint_reach"]==choice["settled_window"]=="PASS" and not d["formal_observation_permission"],"choice/evidence boundary")
    return {"figure_groups":len(read(root/"figures/figure_manifest.json")["figures"]),"preparatory_settling":settlement,"route_planning_only":routes,"bounded_geometry":geometry_stats(root,settlement),"projection_windows":win,"formal_counts":counters,"formal_M0_M6":d["formal_M0_M6"],"recommended_scheme":d["recommended_scheme"],
            "scheme_rows":len(schemes),"scheme_table_sha256":digest(root/"results/schemes.csv"),"window_evidence_sha256":digest(root/"results/window_summary.json")}

def verify_extracted(root):
    from make_windows_handoff import LIST_NAME,FIELDS,register
    listed=csv_rows(root/LIST_NAME)
    check(listed and tuple(listed[0].keys())==FIELDS,"invalid CSV ledger")
    names=set();namespace={}
    for r in listed:
        key=r["path"]
        register(key,False,namespace)
        p=root/key
        check(key not in names and p.is_file() and root.resolve() in p.resolve().parents and not p.is_symlink(),"missing or unsafe member: "+key)
        check(digest(p)==r["sha256"] and p.stat().st_size==int(r["bytes"]),"member mismatch: "+key)
        names.add(key)
    seen=set()
    for directory,dirs,files in os.walk(root,followlinks=False):
        for n in dirs+files:
            q=Path(directory)/n
            check(not q.is_symlink(),"unexpected extracted link: "+str(q))
        seen.update((Path(directory)/n).relative_to(root).as_posix() for n in files)
    check(seen==names|{LIST_NAME},"extracted member set differs from the package ledger")
    sums={}
    for line in (root/"SHA256SUMS").read_text(encoding="utf-8").splitlines():
        sha,key=line.split("  ",1)
        check(key not in sums,"duplicate checksum");sums[key]=sha
    check(sums=={r["path"]:r["sha256"] for r in listed if r["path"]!="SHA256SUMS"},"per-package SHA256SUMS disagrees with CSV")
    check(set(BASE)|{LINKS,"source_snapshot/verify_release.py"}<=names,"required readback input absent")
    return {"payload_files":len(names),"retained_parent_references":len(csv_rows(root/LINKS)),"scientific_readback":stats(root)}

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("root",type=Path,nargs="?",default=Path(__file__).resolve().parents[1])
    args=p.parse_args()
    print(json.dumps(verify_extracted(args.root.resolve()),indent=2,ensure_ascii=False))
