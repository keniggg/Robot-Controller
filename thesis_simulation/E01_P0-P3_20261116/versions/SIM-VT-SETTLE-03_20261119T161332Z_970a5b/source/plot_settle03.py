#!/usr/bin/env python3
"""Read-only SETTLE-03 figures and independent arithmetic; never imports MuJoCo."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
from statistics import mean

import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.patches import FancyBboxPatch
from matplotlib.ticker import MaxNLocator

BLUE, GREEN, AMBER, RED, GRAY, INK = "#215C91", "#14684C", "#99620E", "#A53940", "#687783", "#253747"
plt.rcParams.update({
    "figure.facecolor": "white", "axes.facecolor": "white", "axes.spines.right": False,
    "axes.spines.top": False, "font.family": "DejaVu Sans", "font.size": 10,
    "axes.titleweight": "semibold", "text.color": INK, "axes.labelcolor": INK,
    "xtick.color": INK, "ytick.color": INK, "legend.frameon": False,
    "savefig.facecolor": "white", "pdf.fonttype": 42, "ps.fonttype": 42,
})

GENERATOR = Path(__file__).resolve()
PARENT = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/SIM-VT-SETTLE-01_20261119T104528Z_adc61f")
PARENT_TRACE = PARENT / "settling/preparation/trajectory.jsonl"
PARENT_RESULT = PARENT / "settling/preparation/settling_result.json"
PARENT_MODEL = PARENT / "settling/preparation/scene/model.xml"
HISTORICAL = {PARENT_TRACE:"2f21c544b8d15fb5560dcdbc779e9333e8d4bce100a3e1b7fa8313b76e1b6d7f",
              PARENT_RESULT:"11c4d488312a03dccc6e4c35a8df81467dab47ecdfd4f997b957b89fcb4f4f0f",
              PARENT_MODEL:"f2dc05fafac156151564496982ebadad54f828720a2fc76e673458cd1a8fae57"}
DT, LINEAR, ANGULAR, WINDOW = .002, .00125, .03030029084417448, .200
OLD = .00025


def sha(path):
    with path.open("rb") as stream:
        out = hashlib.sha256()
        for chunk in iter(lambda: stream.read(1024*1024), b""):
            out.update(chunk)
        return out.hexdigest()


def ref(path, root, output=None):
    path = path.resolve()
    for base in (output, root):
        if base is not None:
            try:
                return {"path": str(path.relative_to(base)), "sha256": sha(path)}
            except ValueError:
                pass
    return {"path": str(path), "sha256": sha(path)}


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def csv_out(out, name, rows):
    rows = list(rows)
    if not rows:
        raise ValueError(f"Empty numeric dataset: {name}")
    path = out / "figures/numerical_sources" / (name + ".csv")
    with path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    return path


def theta(a, b):
    a = tuple(x/math.sqrt(sum(y*y for y in a)) for x in a)
    b = tuple(x/math.sqrt(sum(y*y for y in b)) for x in b)
    if sum(x*y for x,y in zip(a,b)) < 0:
        b = tuple(-x for x in b)
    # The difference form resolves tiny changes that acos(dot(a,b)) rounds to zero.
    return 4*math.atan2(math.sqrt(sum((x-y)**2 for x,y in zip(a,b))),
                        math.sqrt(sum((x+y)**2 for x,y in zip(a,b))))


def close(value, expected, atol=1e-12):
    if not math.isclose(value, expected, rel_tol=1e-9, abs_tol=atol):
        raise ValueError(f"Archive field mismatch: {value!r} vs {expected!r}")


def fnum(value):
    if value is None:
        return float("nan")
    if not isinstance(value, (int,float)) or isinstance(value, bool) or not math.isfinite(value):
        raise ValueError(f"Non-finite/untyped archived numeric field {value!r}")
    return float(value)


def trace_rows(path, run_scope, result):
    raw = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]
    if not raw or len(raw) != 1 + raw[-1]["step"]:
        raise ValueError("Raw step stream is incomplete: don't extend or invent plot samples")
    if raw[-1]["step"] != result["steps"] or result.get("trajectory", {}).get("sha256") != sha(path):
        raise ValueError("Physical trace doesn't match receipt")
    if raw[0]["step"] != 0:
        raise ValueError("No nominal observation at step 0")
    pos0 = raw[0]["target_pos_m"]
    quat0 = raw[0]["target_quaternion_wxyz"]
    rows = []
    for i, r in enumerate(raw):
        if r["step"] != i or r["model_sha256"] != HISTORICAL[PARENT_MODEL]:
            raise ValueError("Unrecognized model identity or step ordering")
        if r["source_group_id"] != raw[0]["source_group_id"] or r["run_id"] != raw[0]["run_id"]:
            raise ValueError("Source-group or run identity changed within stream")
        t = fnum(r["simulated_seconds"])
        close(t, i*DT)
        delta = [fnum(v)-fnum(a) for v,a in zip(r["target_pos_m"],pos0)]
        planar = math.hypot(*delta[:2]); total = math.sqrt(sum(v*v for v in delta))
        close(total, r["position_displacement_m"])
        if "horizontal_displacement_m" in r:
            close(planar, r["horizontal_displacement_m"])
        if "signed_vertical_displacement_m" in r:
            close(delta[2], r["signed_vertical_displacement_m"])
        exact_contacts = r["support_contacts"]
        active = [c for c in exact_contacts if c.get("active")]
        if any({c["geom1"],c["geom2"]}!={21,23} for c in exact_contacts):
            raise ValueError("Unexpected geometry identity in exact support records")
        close(sum(c["support_force_up_n"] for c in active), r["support_force_up_n"])
        close(max([max(0., -x["distance_m"]) for x in exact_contacts] or [0.]), r["support_penetration_m"])
        rows.append(dict(
            scope=run_scope, source_group_id=r["source_group_id"], run_id=r["run_id"],
            model_sha256=r["model_sha256"], row_step=i, sim_s=t, monotonic_ns=r["monotonic_ns"],
            vertical_m=delta[2], horizontal_m=planar, center_m=total,
            attitude_geodesic_rad=theta(quat0,r["target_quaternion_wxyz"]),
            footprint_clearance_m=fnum(r.get("footprint_clearance_m")),
            geometric_bottom_overlap_m=fnum(r.get("geometric_bottom_overlap_m")),
            support_force_up_n=fnum(r["support_force_up_n"]), model_weight_n=fnum(r["model_weight_n"]),
            support_solver_depth_m=fnum(r["support_penetration_m"]),
            target_linear_m_s=fnum(r["linear_speed_m_s"]), target_angular_rad_s=fnum(r["angular_speed_rad_s"]),
            target_kinetic_j=fnum(r.get("target_kinetic_j")), support_contacts_count=len(exact_contacts),
            active_contacts_count=len(active), active_support=bool(r["active_support"]),
            stable_sample=bool(r["stable_sample"]), stable_streak=int(r["stable_streak"]),
            observed_window_s=max(0,int(r["stable_streak"])-1)*DT,
            historic_center_025mm_exceeded=total>OLD, guard_failure=r.get("guard_failure") or "",
            stage_guard=json.dumps(r.get("stage_guard"), ensure_ascii=False, sort_keys=True),
            unexpected_pairs=len(r.get("unexpected_pairs", [])),
            warning_counts=sum(r.get("warning_counts", [])),
        ))
    return rows, raw


def stat_summary(rows, receipt, raw):
    def stats(seq, key):
        values = [r[key] for r in seq if math.isfinite(r[key])]
        return None if not values else {"min":min(values), "max":max(values), "mean":mean(values), "end":values[-1]}
    first = next((r for r in rows if r["active_support"]), None)
    exceed = next((r for r in rows if r["historic_center_025mm_exceeded"]), None)
    begin, end = receipt.get("stable_window_step_start"), receipt.get("stable_window_step_end")
    window = ()
    if begin is not None or end is not None:
        if not (isinstance(begin,int) and isinstance(end,int) and 0<=begin<=end<len(rows)):
            raise ValueError("Malformed qualification endpoints")
        window = rows[begin:end+1]
        if not all(r["stable_sample"] and r["active_support"] and r["target_linear_m_s"]<=LINEAR
                   and r["target_angular_rad_s"]<=ANGULAR and not r["guard_failure"] for r in window):
            raise ValueError("Reported stable window conflicts with sampled guards")
        if end-begin < 100:
            raise ValueError("Reported stable window does not span 100 sample intervals")
    pose_diameter = lambda seq: max((math.dist(a["target_pos_m"], b["target_pos_m"])
                                      for i,a in enumerate(seq) for b in seq[:i]),default=0.)
    rotation_diameter = lambda seq: max((theta(a["target_quaternion_wxyz"], b["target_quaternion_wxyz"])
                                          for i,a in enumerate(seq) for b in seq[:i]),default=0.)
    keys = ["vertical_m","horizontal_m","attitude_geodesic_rad","support_force_up_n","support_solver_depth_m",
            "geometric_bottom_overlap_m","footprint_clearance_m","target_linear_m_s","target_angular_rad_s","target_kinetic_j"]
    return dict(model_scope="simulation-only frozen carton proxy; post-step solved force, not measured hardware",
                archived_trace=ref_override(rows[-1]), real_steps=rows[-1]["row_step"], end_sim_s=rows[-1]["sim_s"],
                first_active_step=None if not first else first["row_step"],
                first_historical_limit_exceedance_step=None if not exceed else exceed["row_step"],
                support_steps=sum(r["active_support"] for r in rows[1:]),
                warning_steps=sum(bool(r["warning_counts"]) for r in rows[1:]),
                unexpected_collision_steps=sum(bool(r["unexpected_pairs"]) for r in rows[1:]),
                longest_stable_streak_samples=max(x["stable_streak"] for x in rows),
                terminal_guard=rows[-1]["guard_failure"] or receipt.get("guard_failure"),
                qualified_window={"begin_step":begin,"end_step":end,"boundary_samples":len(window),
                                  "duration_s":(end-begin)*DT, "position_diameter_m":pose_diameter(raw[begin:end+1]),
                                  "angular_diameter_rad":rotation_diameter(raw[begin:end+1])} if window else None,
                full_trace={k:stats(rows,k) for k in keys},
                stable_window={k:stats(window,k) for k in keys} if window else None)


def ref_override(row):
    return {k:row[k] for k in ("scope","source_group_id","run_id","model_sha256")}



def write_trajectory_note(path, metrics, result, new_avail):
    if not new_avail:
        historical = metrics["historical_only"]
        lines = [
            "# SETTLE-03 物理表征轨迹与稳定窗口核对", "",
            "**没有新的物理轨迹。** 本报告未把父版历史步计入本轮。",
            f"父版保留 {historical['real_steps']} 步／{historical['end_sim_s']:.3f} s 原始物理记录。"
            "图 1—3 仅画该历史数据，图 4 记录本轮实际执行边界。",
        ]
    else:
        f = metrics["full_trace"]; end = metrics["real_steps"]
        qualify = metrics["qualified_window"]
        stop = result.get("termination") or result.get("status")
        lines = [
            "# SETTLE-03 物理表征轨迹与稳定窗口核对", "",
            f"**新记录 {end} 个 MuJoCo 积分步／{metrics['end_sim_s']:.3f} s。** "
            + (f"停止类型：`{stop}`。" if stop else "")
            + (f"最后记录的拒绝码：`{metrics['terminal_guard']}`。" if metrics["terminal_guard"] else ""),
            "",
            f"第 {metrics['first_active_step']} 步首次具有活动承托；"
            f"有承托的积分步 {metrics['support_steps']}/{end}。"
            f"本轮首次超过旧 0.250 mm 的记录步：{metrics['first_historical_limit_exceedance_step']}。"
            f"出现非预期碰撞的记录步 {metrics['unexpected_collision_steps']}；"
            f"出现数值告警的记录步 {metrics['warning_steps']}。",
            "",
        ]
        if qualify:
            lines += [
                f"稳定观察覆盖第 **{qualify['begin_step']}–{qualify['end_step']} 步**，"
                f"跨 {qualify['duration_s']:.3f} s、{qualify['boundary_samples']} 个 2 ms 采样边界。"
                f"窗口内任意两点最大位置距离为 {qualify['position_diameter_m']*1e3:.9g} mm，"
                f"最大姿态角距离 {qualify['angular_diameter_rad']:.9g} rad。",
                "",
            ]
        else:
            lines += [
                f"没有完整的 0.200 s 资格窗口。最长连续达标为 {metrics['longest_stable_streak_samples']} 个采样。"
                "不能由本次有限记录断定模型不会稳定。",
                "",
            ]
        lines += ["| 物理量 | 整段最小…最大 | 最后一步 | 资格窗口最小…最大 |", "|---|---:|---:|---:|"]
        for field, label, scale in [
            ("vertical_m","竖直位移 (mm，向上为正)",1e3),("horizontal_m","水平位移 (mm)",1e3),
            ("attitude_geodesic_rad","姿态变化 (rad)",1),
            ("footprint_clearance_m","完整轮廓距台边余量 (mm)",1e3),
            ("support_force_up_n","向上承托力 (mN)",1e3),
            ("support_solver_depth_m","求解接触深度 (mm)",1e3),
            ("geometric_bottom_overlap_m","几何侵入量 (mm)",1e3),
            ("target_linear_m_s","线速度 (mm/s)",1e3),("target_angular_rad_s","角速度 (rad/s)",1),
            ("target_kinetic_j","目标动能 (μJ)",1e6),
        ]:
            ref = f[field]; win = (metrics["stable_window"] or {}).get(field)
            pair = lambda s: f"{s['min']*scale:.8g} … {s['max']*scale:.8g}" if s else "无记录"
            last = f"{ref['end']*scale:.8g}" if ref else "无记录"
            lines.append(f"| {label} | {pair(ref)} | {last} | {pair(win)} |")
        lines += [
            "",
            "支撑力来自每步实际积分后的 `mj_forward` 接触求解，不是冲击瞬间读数或实物力传感器。"
            "约束距离与盒体最低点相对台面的几何侵入量分别统计。静止窗口是连续样本诊断，"
            "不证明步间连续时间误差上界，也不替代独立复核、FCL 或正式运动资格。",
        ]
    lines += [
        "",
        "原始证据、图表来源哈希和重建命令见 [图表条目](../audit/SETTLE-03_figure_entries.json)。"
        "更精确的数值见 [轨迹复算记录](../evaluation/SETTLE-03_trace_metrics.json)。",
    ]
    path.write_text("\n".join(lines)+"\n",encoding="utf-8")


def prep_axes(n, title, subtitle, figure_size=None):
    fig, ax = plt.subplots(n, 1, sharex=True, figsize=figure_size or (8.2,1.50*n+1.5),
                           layout="constrained", squeeze=False)
    fig.suptitle(title, x=.05, ha="left", fontsize=14, fontweight="bold")
    ax = [a[0] for a in ax]
    ax[0].set_title(subtitle, loc="left", color=GRAY, fontsize=9, pad=8, fontweight="normal")
    for a in ax:
        a.grid(axis="y", alpha=.16, color=GRAY)
        a.yaxis.set_major_locator(MaxNLocator(nbins=4))
    ax[-1].set_xlabel("MuJoCo simulation time (s)")
    return fig, ax


def series(ax, rows, key, scale, label, color, style="-", zorder=2):
    if not rows or all(not math.isfinite(x[key]) for x in rows):
        return False
    ax.plot([x["sim_s"] for x in rows], [x[key]*scale for x in rows],
            label=label, color=color, linestyle=style, linewidth=1.7, zorder=zorder)
    return True


def phase_mark(axs, new, result, short=False):
    first = next((r["sim_s"] for r in new if r["active_support"]), None)
    start = result.get("stable_window_step_start") if result else None
    stop = result.get("stable_window_step_end") if result else None
    for a in axs:
        if first is not None:
            a.axvline(first, color=GRAY, linestyle=":", linewidth=.9, zorder=1)
        if start is not None and stop is not None:
            a.axvspan(new[start]["sim_s"],new[stop]["sim_s"],color=GREEN,alpha=.10,zorder=0)
    if start is not None and not short:
        axs[0].text(.99,.96,"Shading: observed stable window", transform=axs[0].transAxes,
                    ha="right",va="top",fontsize=8,color=GREEN)


def save(fig, out, name):
    paths = [
        out/"figures/thesis_png"/(name+".png"),
        out/"figures/thesis_pdf"/(name+".pdf")]
    fig.savefig(paths[0], dpi=250, metadata={"Software":"SETTLE-03 plot_settle03.py"})
    fig.savefig(paths[1], metadata={"Creator":"SETTLE-03 plot_settle03.py","CreationDate":None,"ModDate":None})
    plt.close(fig)
    return paths


def motion_fig(historical,new,result):
    scope = "Blue: SETTLE-03 measured; dashed gray: SETTLE-01, 17 steps only." if new else \
        "Historical SETTLE-01, 17 steps only. No SETTLE-03 physical trajectory."
    fig, ax = prep_axes(3,"Carton motion on the finite support",scope)
    for a,key,unit,scale in zip(ax,["vertical_m","horizontal_m","attitude_geodesic_rad"],
                                ["Vertical (mm)","Horizontal (mm)","Rotation (rad)"],[1e3,1e3,1]):
        series(a,historical,key,scale,"SETTLE-01",GRAY,"--",3)
        series(a,new,key,scale,"SETTLE-03",BLUE,"-",2)
        a.set_ylabel(unit)
    if new:
        phase_mark(ax,new,result)
    return fig


def dynamics_fig(historical,new,result):
    scope = "Actual frozen-proxy dynamics. Force was solved again at the recorded post-step state."
    fig, ax = prep_axes(4,"Support response, compression and motion",scope)
    history_set = historical if not new else ()
    rows = new or history_set
    series(ax[0],rows,"support_force_up_n",1e3,"Solved upward support",BLUE)
    series(ax[0],rows,"model_weight_n",1e3,"Model weight",GRAY,"--")
    series(ax[1],rows,"support_solver_depth_m",1e3,"Constraint distance magnitude",BLUE)
    series(ax[1],rows,"geometric_bottom_overlap_m",1e3,"Box / support plane overlap",AMBER,"--")
    series(ax[2],rows,"target_linear_m_s",1e3,"Speed",BLUE)
    ax[2].axhline(LINEAR*1e3,color=GREEN,linestyle="--",linewidth=1,label="Qualification criterion")
    series(ax[3],rows,"target_angular_rad_s",1,"Angular speed",BLUE)
    ax[3].axhline(ANGULAR,color=GREEN,linestyle="--",linewidth=1,label="Qualification criterion")
    for a,label in zip(ax,["Upward force (mN)","Depth (mm)","Speed (mm/s)","Angular speed (rad/s)"]):
        a.set_ylabel(label)
        a.legend(loc="best",fontsize=8)
    if new:
        phase_mark(ax,new,result,True)
    else:
        ax[0].text(.99,.90,"SETTLE-01 only",transform=ax[0].transAxes,ha="right",fontsize=9,color=GRAY)
    return fig


def phases_fig(rows,result,new_available):
    scope = ("Threshold lines are diagnostics. The legacy displacement crossing is logging only."
             if new_available else "Historical SETTLE-01 shown for comparison. SETTLE-03 not executed.")
    fig, ax = prep_axes(3,"Characterization and qualification are distinct",scope)
    t = [r["sim_s"] for r in rows]
    ax[0].plot(t,[r["center_m"]*1e3 for r in rows],color=BLUE,linewidth=1.7)
    ax[0].axhline(OLD*1e3,color=AMBER,linestyle="--",linewidth=1,label="Historical 0.250 mm")
    ax[0].set_ylabel("Center motion (mm)")
    ax[0].legend(loc="best",fontsize=8)
    ax[1].step(t,[int(r["active_support"]) for r in rows],where="post",color=BLUE,label="Active support")
    ax[1].step(t,[int(r["stable_sample"]) for r in rows],where="post",color=GREEN,
               linestyle="--",label="Individual sample meets stability criteria")
    ax[1].set_yticks([0,1],["No","Yes"])
    ax[1].legend(loc="best",fontsize=8)
    ax[2].plot(t,[r["observed_window_s"] for r in rows],color=GREEN,linewidth=1.7,label="Contiguous sampled window")
    ax[2].axhline(WINDOW,color=GRAY,linestyle="--",linewidth=1,label="Required 0.200 s")
    ax[2].set_ylabel("Qualified span (s)")
    ax[2].legend(loc="best",fontsize=8)
    phase_mark(ax,rows,result)
    return fig


def state_code(acceptance,name):
    entry = acceptance.get(name)
    return entry.get("status","NOT_RUN") if isinstance(entry,dict) else entry if isinstance(entry,str) else "NOT_RUN"


def admission_fig(steps):
    fig, ax = plt.subplots(figsize=(8.6,4.6),layout="constrained")
    fig.suptitle("Cold-start checks and the post-settle state handoff",x=.065,ha="left",
                 fontsize=14,fontweight="bold")
    ax.set_xlim(0,8.7); ax.set_ylim(0,5.1); ax.axis("off")
    for i,(label,status,detail) in enumerate(steps):
        row, col = divmod(i,2)
        x, y = .04+4.37*col, 3.55-1.7*row
        edge = GREEN if status=="PASS" else AMBER if status in ("PARTIAL","REJECTED") else GRAY
        bg = "#edf7f2" if status=="PASS" else "#fff7df" if edge==AMBER else "#f1f4f6"
        ax.add_patch(FancyBboxPatch((x,y),4.15,1.42,boxstyle="round,pad=0.025,rounding_size=.10",
                                    linewidth=1,facecolor=bg,edgecolor=edge))
        ax.text(x+.15,y+1.14,label,color=INK,fontweight="bold",fontsize=10,va="center")
        ax.text(x+.15,y+.84,status.replace("_"," "),color=edge,fontweight="bold",fontsize=8.8,va="center")
        ax.text(x+.15,y+.52,detail,color=INK,fontsize=8.4,va="top",linespacing=1.32)
    return fig


def restore_fig(restored_rows, receipt, static_hold_state):
    fig, ax = plt.subplots(figsize=(8.7,4.1),layout="constrained")
    ax.axis("off")
    fig.suptitle("Stable-state handoff: archived endpoint vs independent recovery",x=.035,ha="left",
                 fontsize=13,fontweight="bold")
    table = ax.table(cellText=[[r["quantity"] + " ("+r["unit"]+")", f"{r['source_value']:.9g}",
                               f"{r['restored_value']:.9g}", f"{r['restored_minus_source']:.4g}"]
                              for r in restored_rows],
                     colLabels=["Physical quantity", "Recorded endpoint", "After mj_forward", "Difference"],
                     cellLoc="left", colLoc="left", colWidths=[.33,.24,.24,.18],
                     bbox=[.02,.16,.96,.72])
    table.auto_set_font_size(False); table.set_fontsize(9)
    for (i,j),cell in table.get_celld().items():
        cell.set_edgecolor("#DCE4EB")
        cell.set_facecolor("#edf4f9" if i==0 else "#f7fbfd" if i%2==0 else "white")
        if i==0:
            cell.set_text_props(weight="bold", color=INK)
    ax.text(.02,.04,f"Source step {receipt['source_step']} / {receipt['source_simulated_seconds']:.3f} s. "
            f"Native hold: {static_hold_state.replace('_',' ')}; no hold data shown.",
            transform=ax.transAxes,fontsize=8.5,color=GRAY)
    return fig


def main(root,out,trace_path,result_path,acceptance_path,restore_path):
    for sub in ("audit","evaluation","reports","figures/thesis_png","figures/thesis_pdf","figures/numerical_sources"):
        (out/sub).mkdir(parents=True,exist_ok=True)
    for p,digest in HISTORICAL.items():
        if sha(p)!=digest:
            raise ValueError(f"Frozen historical artifact changed: {p}")
    old_result = read_json(PARENT_RESULT)
    old_rows,old_raw = trace_rows(PARENT_TRACE,"SETTLE-01 archived previous measurement",old_result)
    if trace_path.exists()!=result_path.exists():
        raise ValueError("Don't plot undocumented partial data without the paired receipt")
    new_avail = trace_path.exists()
    new_result = read_json(result_path) if new_avail else {}
    new_rows,new_raw = trace_rows(trace_path,"SETTLE-03 actual bounded characterization",new_result) if new_avail else ([],[])
    chosen = new_rows or old_rows
    result = new_result if new_avail else old_result
    intake = read_json(acceptance_path) if acceptance_path.exists() else {}
    model_sources = [PARENT_MODEL]
    new_sources = [trace_path,result_path] if new_avail else []
    old_sources = [PARENT_TRACE,PARENT_RESULT]
    acceptance_sources = [acceptance_path] if acceptance_path.exists() else []
    if new_avail:
        policy = new_result.get("policy", {})
        if isinstance(policy,dict) and isinstance(policy.get("path"),str):
            candidate = Path(policy["path"])
            if not candidate.exists():
                rendered = root / "configs" / candidate.name
                candidate = rendered if rendered.exists() else candidate
            if not candidate.exists() or policy.get("sha256")!=sha(candidate):
                raise ValueError("Characterization configuration doesn't match its runtime receipt")
            model_sources.append(candidate)

    metrics = stat_summary(chosen,result,new_raw or old_raw)
    if not new_avail:
        metrics = {"new_physics_steps":0,"historical_only":metrics}
    summary_path = out/"evaluation"/"SETTLE-03_trace_metrics.json"
    summary_path.write_text(json.dumps(metrics,ensure_ascii=False,indent=2,allow_nan=False)+"\n",encoding="utf-8")
    accepted = metrics.get("qualified_window") if new_avail else None
    restored = read_json(restore_path) if restore_path and restore_path.exists() else None
    restore_sources = [restore_path] if restored else []
    cards = [
        ("Cold-start geometry", "REJECTED", "Archived initial pose: no active support.\n1 nm depth check belongs to this gate."),
        ("Physical characterization", state_code(intake,"PHYSICAL_CHARACTERIZATION"), 
         f"{new_rows[-1]['row_step']} new physical steps.\nNo motion permission from this result." if new_avail else "No new measured trajectory.\nNo motion permission from this result."),
        ("Post-settle qualification", state_code(intake,"STATIONARY_QUALIFICATION"),
         f"Sampled support window: {accepted['duration_s']:.3f} s.\nThis is not an original cold-start PASS." if accepted else "No qualifying new sampled window.\nOriginal cold-start result is separate."),
        ("State restore and revalidation", state_code(intake,"POST_SETTLE_REVALIDATION"), 
         "Full integration state, then mj_forward.\nNo manual zeroing, no cold-gate alias."),
        ("Native FCL with actual pose", state_code(intake,"NATIVE_FCL_RECHECK"), 
         "Requires current target geometry/pose.\nOlder stationary plan is not reused."),
        ("Native static hold", state_code(intake,"STATIC_HOLD_PILOT"),
         "Requires same-state FCL and original\nexecution admission; no closer motion."),
    ]
    names = ("SETTLE-03_motion", "SETTLE-03_dynamics", "SETTLE-03_stages", "SETTLE-03_handoff")
    motion = csv_out(out,names[0],old_rows+new_rows)
    dynamics = csv_out(out,names[1],chosen)
    phase = csv_out(out,names[2],chosen)
    handoff = csv_out(out,names[3],(dict(stage=a,status=b,evidence=c.replace("\n"," ")) for a,b,c in cards))
    definitions = [
        (names[0],motion_fig(old_rows,new_rows,new_result),[motion],
         model_sources+old_sources+new_sources,"historical comparison and measured characterization" if new_avail else "historical trace only"),
        (names[1],dynamics_fig(old_rows,new_rows,new_result),[dynamics],
         model_sources+(new_sources or old_sources),"physical time series if present; no hardware inference"),
        (names[2],phases_fig(chosen,result,new_avail),[phase],
         model_sources+(new_sources or old_sources)+acceptance_sources,"sampled gates on named physical trace"),
        (names[3],admission_fig(cards),[handoff],
         model_sources+old_sources+new_sources+acceptance_sources+restore_sources,"reported outcomes separated by verification phase"),
    ]
    if accepted and restored and restored.get("restore_import_completed") and isinstance(restored.get("recomputed"),dict):
        source_step = restored["source_step"]
        if not (0 <= source_step < len(new_raw)):
            raise ValueError("Restoration refers to unknown step")
        original, recovered = new_raw[source_step], restored["recomputed"]
        values = [
           ("Target center z", "mm", original["target_pos_m"][2], recovered["target_pos_m"][2], 1e3),
           ("Linear speed", "mm/s", original["linear_speed_m_s"], recovered["linear_speed_m_s"], 1e3),
           ("Angular speed", "rad/s", original["angular_speed_rad_s"], recovered["angular_speed_rad_s"], 1),
           ("Upward support", "mN", original["support_force_up_n"], recovered["support_force_up_n"], 1e3),
           ("Solver contact depth", "mm", original["support_penetration_m"], recovered["support_penetration_m"], 1e3),
        ]
        compare = [dict(quantity=q,unit=u,source_value=x*scale,restored_value=y*scale,
                        restored_minus_source=(y-x)*scale) for q,u,x,y,scale in values]
        name = "SETTLE-03_recovery"
        csv_restore = csv_out(out,name,compare)
        definitions.append((name,restore_fig(compare,restored,state_code(intake,"STATIC_HOLD_PILOT")),[csv_restore],
                            model_sources+new_sources+restore_sources+acceptance_sources,
                            "same source step vs independently reconstructed state; no static-hold sample"))
    manifest = []
    for i,(name,fig,numerical,sources,scope) in enumerate(definitions,1):
        manifest.append(dict(id=name,number=i,scope=scope,source_group_id=chosen[0]["source_group_id"],
                             source=[ref(p,root) for p in dict.fromkeys(sources)],
                             generator=ref(GENERATOR,root),outputs=[ref(p,root,out) for p in save(fig,out,name)],
                             numerical_source=[ref(p,root,out) for p in numerical],
                             replay="python3 -B source/plot_settle03.py --root . --output SCRATCH"))
    (out/"audit/SETTLE-03_figure_entries.json").write_text(
        json.dumps(manifest,ensure_ascii=False,indent=2)+"\n",encoding="utf-8")
    write_trajectory_note(out/"reports"/"P4_物理表征轨迹与稳定窗口.md",metrics,new_result,new_avail)
    print(f"{len(manifest)} figure pairs and arithmetic analysis generated; new physical trace present: {new_avail}")


if __name__ == "__main__":
    arg = argparse.ArgumentParser(description=__doc__)
    arg.add_argument("--root", type=Path, required=True, help="Version root; read only when --output differs")
    arg.add_argument("--output", type=Path, default=None)
    arg.add_argument("--trace", type=Path, default=Path("characterization/physical/trajectory.jsonl"))
    arg.add_argument("--receipt", type=Path, default=Path("characterization/physical/settling_result.json"))
    arg.add_argument("--acceptance", type=Path, default=Path("evaluation/acceptance.json"))
    arg.add_argument("--restore", type=Path, default=None)
    a = arg.parse_args()
    root = a.root.resolve()
    candidate = root / a.restore if a.restore else None
    if candidate is None:
        candidates = sorted(p for folder in ("characterization","runs") for p in
                            (root/folder).rglob("post_settle_revalidation.json"))
        if len(candidates) > 1:
            raise ValueError("Multiple revalidations; pass the exact restore receipt with --restore")
        candidate = candidates[0] if candidates else None
    main(root,(a.output or root).resolve(),root/a.trace,root/a.receipt,root/a.acceptance,candidate)
