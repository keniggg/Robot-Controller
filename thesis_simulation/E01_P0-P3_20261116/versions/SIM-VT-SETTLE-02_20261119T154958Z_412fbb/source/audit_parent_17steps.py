#!/usr/bin/env python3
"""Read-only forensic reconstruction. No MuJoCo process, integration, or rendering."""
import argparse
import csv
import hashlib
import itertools
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

PREF = Path("settling/preparation")
TRACE = PREF / "trajectory.jsonl"
RESULT = PREF / "settling_result.json"
POLICY = Path("configs/settling_policy.json")
MODEL = PREF / "scene/model.xml"
PAIR = PREF / "support_pair_before_integration.json"
INIT = PREF / "research_carton_initial.json"
GUARD_SRC = Path("source/worktree/simulation_validation/research_carton_settling.py")
DECISIONS = Path("audit/decision_log.jsonl")

def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def read(path):
    return json.loads(path.read_text(encoding="utf-8"))

def write_json(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")

def write_csv(path, rows):
    with path.open("w", encoding="utf-8", newline="") as stream:
        w = csv.DictWriter(stream, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

def xyz(xs, prefix):
    return {f"{prefix}_{c}": v for c, v in zip("xyz", xs)}

def quat_angle(q0, q):
    # Relative unit quaternion vector, atan2; stable for near-zero rotations.
    q = q / np.linalg.norm(q)
    c = q0 / np.linalg.norm(q0)
    w = float(np.dot(c, q))
    v = c[0] * q[1:] - q[0] * c[1:] - np.cross(c[1:], q[1:])
    return 2 * math.atan2(np.linalg.norm(v), abs(w))

def rot(q):
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])

def run(parent, out):
    for directory in ("evaluation","audit","figures/numerical_sources","figures/thesis_png","figures/thesis_pdf"):
        (out/directory).mkdir(parents=True,exist_ok=True)
    sums = {}
    for line in (parent / "SHA256SUMS").read_text(encoding="utf-8").splitlines():
        sha, rel = line.split("  ", 1)
        file = Path(rel)
        if file in sums or file.is_absolute() or ".." in file.parts:
            raise ValueError(f"Invalid manifest path: {rel}")
        sha_actual = digest(parent / file)
        if sha != sha_actual:
            raise ValueError(f"SHA256 mismatch: {file}")
        sums[file] = sha_actual
    trace = [json.loads(line) for line in (parent / TRACE).read_text(encoding="utf-8").splitlines()]
    result = read(parent / RESULT)
    policy = read(parent / POLICY)
    initial_guard = read(parent / INIT)
    pair = read(parent / PAIR)
    model = ET.parse(parent / MODEL).getroot()
    target, support = [model.find(f".//geom[@name='{name}']") for name in ("target_obb", "carton_work_support_geom")]
    def vector(el, field):
        return np.array([float(v) for v in el.attrib[field].split()])
    assert target is not None and support is not None and target.attrib["type"] == support.attrib["type"] == "box"
    assert all(key not in geom.attrib for geom in (target, support) for key in ("quat", "euler", "axisangle", "xyaxes", "zaxis"))
    assert "pos" not in target.attrib and model.find(".//body[@name='detected_support']").attrib["pos"] == "0 0 0"
    table_pos, table_half = vector(support, "pos"), vector(support, "size")
    # Archived binding measured the finite-table transform and dimensions before integration.
    bound = next(g for g in pair["static_fixture"] if g["id"] == "carton_work_support")
    np.testing.assert_allclose(table_pos, bound["pos_m"], rtol=0, atol=1e-15)
    np.testing.assert_allclose(table_half * 2, bound["size_m"], rtol=0, atol=1e-15)
    table_min, table_max = table_pos - table_half, table_pos + table_half
    up = np.array([0., 0., 1.])
    target_half = vector(target, "size")
    local_corners = np.array(list(itertools.product((-1, 1), repeat=3))) * target_half
    pos0 = np.array(trace[0]["target_pos_m"])
    quat0 = np.array(trace[0]["target_quaternion_wxyz"])
    assert result["steps"] == len(trace) - 1 == 17
    assert [i["step"] for i in trace] == list(range(result["steps"] + 1))
    assert (result["trajectory"]["sha256"], result["policy"]["sha256"], result["model"]["sha256"]) == (sums[TRACE], sums[POLICY], sums[MODEL])
    assert result["guard_failure"] == trace[-1]["guard_failure"] and not result["passed"]
    assert pair["initial_support_records"] == len(trace[0]["support_contacts"]) == pair["physics_steps"] == 0
    assert initial_guard["reason"] == pair["guard"] == result["original_start_guard"]
    assert all(i["actuator_position_reference"] == trace[0]["actuator_position_reference"] for i in trace)
    prev = pos0
    path_total_xy, path_total_z = 0., 0.
    motion, contacts, states, guards = [], [], [], []
    roles = pair["roles"]
    target_id, support_id = roles["target_obb"]["geom_id"], roles["carton_work_support_geom"]["geom_id"]
    for r in trace:
        step, t = r["step"], r["simulated_seconds"]
        assert math.isclose(t, step * policy["dt_s"], abs_tol=1e-15)
        assert r["model_sha256"] == sums[MODEL]
        p, q = np.array(r["target_pos_m"]), np.array(r["target_quaternion_wxyz"])
        P = p + local_corners @ rot(q).T
        d = p - pos0
        xy = float(np.linalg.norm(d[:2]))
        path_total_xy += float(np.linalg.norm((p-prev)[:2]))
        path_total_z += float(abs((p-prev)[2]))
        prev = p
        min_xy_margin = float(min(*(P[:, :2].min(0)-table_min[:2]), *(table_max[:2]-P[:, :2].max(0))))
        bottom_overlap = max(0., float(table_max[2]-P[:, 2].min()))
        cs = r["support_contacts"]
        assert all({c["geom1"], c["geom2"]} == {target_id, support_id} for c in cs)
        active = [c for c in cs if c["active"]]
        assert all(0 <= c["efc_address"] < r["constraint_count"] for c in active)
        normal_force = math.fsum(c["normal_force_n"] for c in active)
        footprint_inside = min_xy_margin >= 0.
        force_up = math.fsum(c["support_force_up_n"] for c in active)
        np.testing.assert_allclose(force_up, r["support_force_up_n"], rtol=0, atol=3e-17)
        m = dict(step=step, time_s=t, mono_ns=r["monotonic_ns"],
                 **xyz(p,"center_m"), **xyz(d,"delta_m"), horizontal_disp_m=xy,
                 vertical_down_disp_m=-float(d[2]), resultant_disp_m=float(np.linalg.norm(d)),
                 horizontal_total_path_m=path_total_xy, vertical_total_path_m=path_total_z,
                 **{f"q_{a}": c for a,c in zip("wxyz",q)},
                 quat_rotation_rad=quat_angle(quat0,q), archived_quat_rotation_rad=r["orientation_displacement_rad"],
                 target_tilt_rad=math.atan2(float(np.linalg.norm((rot(q)@up)[:2])),float((rot(q)@up)[2])),
                 **xyz(r["target_linear_velocity_m_s"], "v_m_s"), linear_speed_m_s=r["linear_speed_m_s"],
                 **xyz(r["target_angular_velocity_rad_s"],"omega_rad_s"), angular_speed_rad_s=r["angular_speed_rad_s"],
                 **xyz(r["target_qacc_world_m_s2"], "a_m_s2"),
                 support_points=len(cs), active_support_points=len(active), active_support=r["active_support"],
                 normal_force_sum_n=normal_force, force_up_n=force_up, weight_n=r["model_weight_n"],
                 weight_plus_m_a_z_n=r["weight_plus_vertical_accel_n"], max_solver_depth_m=r["support_penetration_m"],
                 geometric_bottom_overlap_m=bottom_overlap, footprint_min_table_edge_m=min_xy_margin,
                 footprint_inside_table_xy=footprint_inside, footprint_min_x_m=float(P[:,0].min()),
                 footprint_max_x_m=float(P[:,0].max()), footprint_min_y_m=float(P[:,1].min()),
                 footprint_max_y_m=float(P[:,1].max()), lowest_corner_z_m=float(P[:,2].min()),
                 all_contacts=len(r["all_pairs"]), unexpected_contacts=len(r["unexpected_pairs"]),
                 warning_count=sum(r["warning_counts"]), constraint_count=r["constraint_count"],
                 stable_sample=r["stable_sample"], stable_streak=r["stable_streak"],
                 guard_failure=r.get("guard_failure",""),
                 old_movement_limit_m=policy["maximum_position_displacement_m"],
                 old_solver_depth_limit_m=policy["maximum_support_penetration_m"],
                 old_linear_speed_limit_m_s=policy["terminal_linear_speed_max_m_s"],
                 old_angular_speed_limit_rad_s=policy["terminal_angular_speed_max_rad_s"],
                 old_stationary_duration_s=policy["stationary_duration_s"])
        motion.append(m)
        states.append(dict(step=step, time_s=t, **{f:r[f] for f in ("robot_qpos","robot_qvel","actuator_position_reference","actuator_force","opening_m","warning_counts","all_pairs","unexpected_pairs")}))
        guards.append(dict(step=step, time_s=t, phase="original_initial_gate" if step == 0 else "old_preparation",
                           event=initial_guard["reason"] if step == 0 else r.get("guard_failure"),
                           warning_counts=r["warning_counts"], unexpected_pairs=r["unexpected_pairs"],
                           watchdog_event=None, stable_sample=r["stable_sample"], stable_streak=r["stable_streak"]))
        for idx,c in enumerate(cs):
            pt = np.array(c["position_m"])
            margin = float(min(*(pt[:2]-table_min[:2]), *(table_max[:2]-pt[:2])))
            contacts.append(dict(step=step, time_s=t, row_contact_index=idx, geom1=c["geom1"], geom2=c["geom2"],
                                 body1=c["body1"], body2=c["body2"],
                                 **xyz(pt, "p_m"), **xyz(c["normal_contact_frame"],"pair_normal"),
                                 **xyz(c["normal_world"],"on_target_normal"),
                                 signed_dist_m=c["distance_m"], depth_m=max(0.,-c["distance_m"]),
                                 constraint_address=c["efc_address"], constraint_type=c["constraint_type"], active=c["active"],
                                 **{f"contact_{k}":v for k,v in zip(("f_normal_n","f_t1_n","f_t2_n","tau_normal_nm","tau_t1_nm","tau_t2_nm"),c["force_torque_contact_frame"])},
                                 force_up_n=c["support_force_up_n"], xy_inside_table=margin>=0.,
                                 point_min_table_edge_m=margin))
    assert result["active_support_steps"] == sum(m["active_support"] for m in motion)
    assert result["maximum_penetration_m"] == max(m["max_solver_depth_m"] for m in motion)
    assert result["terminal_stable_samples"] == motion[-1]["stable_streak"]
    assert len(contacts)==sum(m["support_points"] for m in motion) and len(contacts)>0
    base = out / "figures/numerical_sources"
    write_csv(base/"SETTLE-02_parent_motion.csv", motion)
    write_csv(base/"SETTLE-02_parent_support_points.csv", contacts)
    write_json(out/"evaluation/SETTLE-02_parent_robot_states.json", states)
    write_json(out/"evaluation/SETTLE-02_parent_guard_events.json", dict(
        archived_decisions=[json.loads(l) for l in (parent/DECISIONS).read_text(encoding="utf-8").splitlines()],
        sample_events=guards,
        terminal_code=result["guard_failure"], source_scope="SETTLE-01 history only"))
    first,last = motion[1],motion[-1]
    source_names = [TRACE,RESULT,POLICY,MODEL,PAIR,INIT,GUARD_SRC,DECISIONS]
    d = dict(parent=str(parent), parent_receipts=len(sums), parent_manifest_sha256=digest(parent/"SHA256SUMS"),
             sources=[dict(path=str(parent/k), sha256=sums[k]) for k in source_names],
             archived_steps=result["steps"], archived_end_s=result["simulated_seconds"],
             original_init_failure=initial_guard["reason"], archived_stop=result["guard_failure"],
             max_xy_displacement_m=max(m["horizontal_disp_m"] for m in motion),
             final_dz_m=last["delta_m_z"], max_rotation_rad=max(m["quat_rotation_rad"] for m in motion),
             max_tilt_rad=max(m["target_tilt_rad"] for m in motion),
             max_omega_rad_s=max(m["angular_speed_rad_s"] for m in motion),
             first_downward_displacement_m=first["vertical_down_disp_m"], first_linear_speed_m_s=first["linear_speed_m_s"],
             first_up_force_n=first["force_up_n"], last_up_force_n=last["force_up_n"], max_solver_depth_m=last["max_solver_depth_m"],
             last_geometric_bottom_overlap_m=last["geometric_bottom_overlap_m"], last_linear_speed_m_s=last["linear_speed_m_s"],
             min_edge_margin_m=min(m["footprint_min_table_edge_m"] for m in motion),
             all_support_points=len(contacts), active_support_points=sum(c["active"] for c in contacts),
             table_top_z_m=float(table_max[2]), table_x_m=[float(table_min[0]),float(table_max[0])],
             table_y_m=[float(table_min[1]),float(table_max[1])], target_half_sizes_m=target_half.tolist(),
             stable_samples=sum(m["stable_sample"] for m in motion),
             max_robot_arm_tracking_error_rad=max(max(abs(x-y) for x,y in zip(s["robot_qpos"][:6],s["actuator_position_reference"][:6])) for s in states),
             max_robot_arm_speed_rad_s=max(max(abs(x) for x in s["robot_qvel"][:6]) for s in states),
             opening_range_m=[min(s["opening_m"] for s in states),max(s["opening_m"] for s in states)],
             unexpected_contacts=sum(m["unexpected_contacts"] for m in motion), warnings=sum(m["warning_count"] for m in motion))
    write_json(out/"audit/SETTLE-02_parent_trace_verification.json",d)
    plot(out, motion, contacts, d)

def plot(out, m, cs, context):
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib import pyplot as plt
    from matplotlib.ticker import MaxNLocator
    plt.rcParams.update({"font.size":11,"axes.spines.top":False,"axes.spines.right":False,
                         "axes.grid":True,"grid.alpha":.25,"pdf.fonttype":42,"figure.dpi":140})
    a=np.array([d["time_s"] for d in m])*1000
    def y(k,fac=1):return np.array([d[k] for d in m])*fac
    plots=[]
    def save(fig, stem, title, points=False):
        outputs=[]
        for suffix in ("png","pdf"):
            path=out/f"figures/thesis_{suffix}/{stem}.{suffix}"
            meta={"CreationDate":None, "ModDate":None} if suffix=="pdf" else {}
            fig.savefig(path,dpi=300,metadata=meta)
            outputs.append(dict(path=str(path.relative_to(out)),sha256=digest(path)))
        plt.close(fig)
        numeric=[out/"figures/numerical_sources/SETTLE-02_parent_motion.csv"]
        if points:numeric.append(out/"figures/numerical_sources/SETTLE-02_parent_support_points.csv")
        script=Path(__file__).resolve()
        plots.append(dict(id=stem,title=title, scope="archived SETTLE-01 physical run, no new samples",
                          trial_source_group="SIM-VT-SETTLE-01_pre_admission_carton_01",
                          source=context["sources"],outputs=outputs,
                          numerical_source=[dict(path=str(a.relative_to(out)),sha256=digest(a)) for a in numeric],
                          generator=dict(path="source/audit_parent_17steps.py",sha256=digest(script))))
    def time_ax(ax):
        ax.axvline(a[-1],color="#a94442",lw=1,ls="--",alpha=.8)
        ax.set_xlim(-.4,a[-1]+.6)
        ax.set_xlabel("Archived simulation time (ms)")
    f,axs=plt.subplots(1,2,figsize=(9.2,3.8),layout="constrained")
    f.suptitle("SETTLE-01 | motion decomposition (17 steps)")
    l=axs[0];l.plot(a,y("vertical_down_disp_m",1000),"o-",ms=3.5,color="#14668b",label="Vertical downward")
    l.plot(a,y("horizontal_disp_m",1000),"s-",ms=2.5,color="#478b58",label="Horizontal")
    l.axhline(m[0]["old_movement_limit_m"]*1000,color="#a94442",ls=":",label="Old resultant limit")
    l.set_ylabel("Displacement from start (mm)");time_ax(l);l.legend(frameon=False,loc="center right",fontsize=9)
    l=axs[1];xmin,xmax=context["table_x_m"]; ymin,ymax=context["table_y_m"]
    l.plot([xmin,xmax,xmax,xmin,xmin],[ymin,ymin,ymax,ymax,ymin],lw=1.5,color="#343840",label="Worktable footprint")
    last=[c for c in cs if c["step"]==m[-1]["step"]]
    H=np.array([[r["p_m_x"],r["p_m_y"]] for r in last]); order=np.argsort(np.arctan2(*(H-H.mean(0))[:,::-1].T)); H=H[order]
    l.fill(H[:,0],H[:,1],color="#14668b",alpha=.25);l.plot(H[:,0],H[:,1],"o",ms=4,color="#14668b",label="Step 17 contact points")
    l.plot(m[-1]["center_m_x"],m[-1]["center_m_y"],"x",ms=8,color="#a94442",label="Target center")
    l.set(xlabel="World x (m)",ylabel="World y (m)",aspect="equal")
    l.legend(frameon=False,loc="upper right",bbox_to_anchor=(.96,.93),fontsize=8)
    save(f,"SETTLE-02_parent_motion_components","Historical vertical/planar displacement and support region",True)

    f,axs=plt.subplots(3,1,figsize=(7.7,6.8),sharex=True,layout="constrained")
    f.suptitle("SETTLE-01 | contact transient, post-step forward solve")
    axs[0].plot(a,y("linear_speed_m_s",1000),"o-",ms=3,color="#14668b",label="Target speed")
    axs[0].axhline(m[0]["old_linear_speed_limit_m_s"]*1000,color="#555",ls=":",label="Static speed criterion")
    axs[0].set_ylabel("Speed (mm/s)")
    axs[1].plot(a,y("force_up_n",1000),"o-",ms=3,color="#14668b",label="Upward solved force")
    axs[1].axhline(y("weight_n",1000)[0],color="#555",ls=":",label="Model weight")
    axs[1].set_ylabel("Force (mN)")
    axs[2].plot(a,y("max_solver_depth_m",1000),"o-",ms=3,color="#14668b",label="Max solver contact depth")
    axs[2].plot(a,y("geometric_bottom_overlap_m",1000),"s-",ms=2.5,color="#a66b1a",label="Geometric bottom overlap")
    axs[2].set_ylabel("Depth (mm)")
    for l in axs:
        time_ax(l);l.legend(frameon=False,loc="center right",fontsize=9)
        if l is not axs[-1]: l.set_xlabel("")
    save(f,"SETTLE-02_parent_contact_transient","Historical linear speed, upward force, and distinct depth measures")

    f,ax=plt.subplots(1,1,figsize=(8.7,3.4),layout="constrained")
    f.suptitle("SETTLE-01 | original qualification trace")
    ymap=[("Activity evidence",y("active_support")),("Speed criterion",y("linear_speed_m_s")<=y("old_linear_speed_limit_m_s")),
          ("Stable sample",y("stable_sample")),("Movement guard stop",np.array([bool(r["guard_failure"]) for r in m]))]
    for i,(label, mask) in enumerate(ymap):
        ax.scatter(a,np.full(len(a),i),marker="|",s=56,c="#aab5bd",linewidths=1)
        ax.scatter(a[mask.astype(bool)],np.full(np.sum(mask.astype(bool)),i),marker="o",s=24,c="#14668b" if i<3 else "#a94442",label=label)
    ax.invert_yaxis(); ax.set_yticks(range(len(ymap)),[k for k,_ in ymap]);ax.grid(axis="x")
    ax.xaxis.set_major_locator(MaxNLocator(nbins=9,integer=True));time_ax(ax)
    ax.text(.45,.07,"No continuous stable sample window",transform=ax.transAxes,fontsize=10,color="#343840")
    save(f,"SETTLE-02_parent_guard_timeline","Historical activity, speed, qualification, and original stop")
    write_json(out/"audit/SETTLE-02_parent_figure_entries.json",plots)

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--parent",type=Path,required=True)
    p.add_argument("--output",type=Path,required=True)
    args=p.parse_args()
    run(args.parent.resolve(),args.output.resolve())
