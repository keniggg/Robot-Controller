"""Build thesis figures and a measurement report from actual GRIP-01 trials."""
import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from eval_grip01 import TRIALS, load, read_rows, ref, trial_files, verified_source_data, write_json

PROTOCOL = "configs/protocol.json"
SCOPE = "Simulation-derived | abstract tactile | r27 component object"
COLORS = {"G0": "#222F43", "G1": "#0E7A73", "G2": "#A84B32", "G3": "#365EA9", "G4": "#74802E"}


def csv_table(path, headings, rows):
    with path.open("x", encoding="utf-8", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(headings)
        writer.writerows(rows)


def plot_save(root, fig, name, numeric, inputs, trials, *, assumed=False):
    fig.suptitle(SCOPE, fontsize=10, color="#526177")
    outputs = {}
    for extension in ("png", "pdf"):
        path = root / "figures" / f"{name}.{extension}"
        if path.exists():
            raise FileExistsError(path)
        fig.savefig(path, format=extension, dpi=220, bbox_inches="tight",
                    metadata={"CreationDate": None} if extension == "pdf" else None)
        outputs[extension] = ref(root, path)
    plt.close(fig)
    return {
        "figure_id": name, "scope": SCOPE, "assumed_transport_included": assumed,
        "trial_sources": {row["trial_id"]: {"step_range": [1, row["physical_steps"]],
                          "time_range_s": row["time_range_s"], "model_sha256": row["model_sha256"],
                          "run_id": row["run_id"]} for row in trials},
        "numeric_source": ref(root, numeric), "inputs": [ref(root, p) for p in inputs if p.is_file()],
        "outputs": outputs, "protocol": ref(root, root / PROTOCOL),
        "execution_source": ref(root, root / "source/execution_manifest.json"),
        "plotter": ref(root, Path(__file__).resolve()),
        "evaluator": ref(root, Path(__file__).resolve().with_name("eval_grip01.py")),
    }


def style(ax):
    ax.spines[["right", "top"]].set_visible(False)
    ax.grid(alpha=.22, linewidth=.65)
    ax.set_axisbelow(True)


def curve_figure(root, physical):
    fig, axes = plt.subplots(3, 1, figsize=(9.6, 7.2), sharex=True, layout="constrained")
    name = "figure_A_trajectory"
    numeric, inputs, table = root / "figures" / f"{name}.csv", [], []
    for case in physical:
        trial = case["trial_id"]
        files, raw, _, _, arr = verified_source_data(root, trial)
        inputs += [files["trajectory"], files["model"], root / "evaluation" / f"{trial}.json"]
        t = np.asarray([v["simulation_time_sec"] for v in raw])
        _, v, u, aperture = arr
        guide = 1e3 * (u[:, -1] - u[:, -2])
        measured = 1e3 * aperture
        left, right = (1e3 * v[:, k] for k in (-2, -1))
        rate = right - left
        table.extend(zip([trial] * len(t), [r["real_mj_step_calls"] for r in raw], t, guide, measured, left, right, rate))
        color = COLORS[trial]
        axes[0].plot(t, guide, color=color, lw=1.05, alpha=.65, ls="--", label=trial + " reference")
        axes[0].plot(t, measured, color=color, lw=1.55, label=trial + " mesh gap")
        axes[1].plot(t, rate, color=color, lw=1.15, alpha=.85, label=trial)
        axes[2].plot(t, left, color=color, alpha=.65, lw=.95)
        axes[2].plot(t, right, color=color, alpha=.65, lw=.95, ls="--")
        if case["metrics"]:
            for ax in axes:
                ax.axvline(case["metrics"]["request_time_s"], color=color, ls=":", lw=.75)
    csv_table(numeric, ["trial_id", "step", "t_s", "reference_mm", "cad_gap_mm", "left_mm_s", "right_mm_s", "gap_mm_s"], table)
    axes[0].set(ylabel="Aperture (mm)", title="Original reference, physical aperture and finger speeds")
    axes[1].set(ylabel="Signed gap rate (mm/s)")
    axes[2].set(xlabel="MuJoCo post-step time (s)", ylabel="Finger speed (mm/s)", title="Left solid, right dashed")
    axes[0].legend(loc="best", fontsize=7, ncols=min(3, len(physical)), frameon=False)
    axes[1].legend(fontsize=8, frameon=False)
    for ax in axes:
        style(ax)
    return plot_save(root, fig, name, numeric, inputs, physical, assumed=any(c["trial_id"] in ("G3", "G4") for c in physical))


EVENTS = ("sensor acquisition", "sensor delivery", "R0 state", "E04 advice", "STOP sent", "STOP received",
          "STOP accepted", "held reference selected", "first actual writer readback",
          "first affected integration step", "feedback confirmed", "physical stop confirmed", "HOLD window end")


def event_rows(root, case):
    metric, receipts = case["metrics"], case["receipts"]
    origin = case["request_origin"] or {}
    clocks = origin.get("clocks") or {}
    events = read_rows(trial_files(root, case["trial_id"])["receipts"])
    received = next((e for e in events if e["event"] == "stop_received"
                     and metric["request_step"] == e["step"]), {})
    return [
        (clocks.get("source_time_s"), None), (clocks.get("delivery_time_s"), None),
        (clocks.get("decision_time_s"), clocks.get("r0_produced_monotonic_ns")),
        (clocks.get("decision_time_s"), clocks.get("e04_produced_monotonic_ns")),
        (receipts["request"]["time_s"], receipts["request"]["wall_ns"]),
        (received.get("time_s"), received.get("wall_ns")),
        (receipts["accepted"]["time_s"], receipts["accepted"]["wall_ns"]),
        (receipts["first_reference_change"]["time_s"], receipts["first_reference_change"]["wall_ns"]),
        (receipts["first_write"]["time_s"], receipts["first_write"]["wall_ns"]),
        (metric["first_affected_post_step_time_s"], None),
        (receipts["first_feedback_confirmation"]["time_s"], receipts["first_feedback_confirmation"]["wall_ns"]),
        (metric["stop_confirmed_s"], (case.get("online_physical_stop_confirmation") or {}).get("wall_ns")),
        ((metric["hold_window"] or {}).get("end_time_s"), (case.get("online_hold_end") or {}).get("wall_ns")),
    ]


def timeline_figure(root, stopped):
    name = "figure_B_timeline"
    numeric = root / "figures" / f"{name}.csv"
    table, inputs = [], []
    fig, ax = plt.subplots(figsize=(9.2, 6), layout="constrained")
    for case in stopped:
        trial, m = case["trial_id"], case["metrics"]
        readings = [(i, 1000 * (t - m["request_time_s"]), t, wall)
                    for i, (t, wall) in enumerate(event_rows(root, case)) if t is not None]
        table.extend((trial, EVENTS[i], elapsed, t, wall) for i, elapsed, t, wall in readings)
        ax.plot([v[1] for v in readings], [v[0] for v in readings], marker="o",
                label=trial, ms=4.4, lw=1.05, color=COLORS[trial], alpha=.85)
        inputs.extend((root / "evaluation" / f"{trial}.json", trial_files(root, trial)["receipts"]))
    csv_table(numeric, ["trial_id", "event", "relative_sim_ms", "absolute_sim_s", "wall_monotonic_ns_if_measured"], table)
    ax.set_xscale("symlog", linthresh=5)
    ax.axvline(0, color=".45", linewidth=.7)
    ax.set(yticks=range(len(EVENTS)), yticklabels=EVENTS, xlabel="Time relative to STOP request (simulation ms, symlog)",
           title="Causal observation and execution milestones")
    ax.invert_yaxis()
    ax.legend(frameon=False, fontsize=8)
    style(ax)
    return plot_save(root, fig, name, numeric, inputs, stopped, assumed=any(c["trial_id"] in ("G3", "G4") for c in stopped))


def metric_figure(root, stopped):
    name = "figure_C_stop_hold"
    numeric = root / "figures" / f"{name}.csv"
    labels = [case["trial_id"] for case in stopped]
    inputs = [root / "evaluation" / f"{trial}.json" for trial in labels]
    fields = ("extra_closing_mm", "hold_drift_mm", "confirmed_delay_ms")
    entries = [
        (case["trial_id"], 1e3 * m["maximum_extra_closing_m"],
         None if not m["hold_window"] else 1e3 * m["hold_window"]["max_abs_opening_drift_m"],
         None if m["request_to_confirmed_stop_s"] is None else 1e3 * m["request_to_confirmed_stop_s"])
        for case in stopped for m in [case["metrics"]]
    ]
    csv_table(numeric, ["trial_id", *fields], entries)
    fig, panels = plt.subplots(1, 3, figsize=(10, 4), layout="constrained")
    titles = ("Maximum additional closing (mm)", "Maximum HOLD drift (mm)", "Request to confirmed stop (ms)")
    for i, (ax, title) in enumerate(zip(panels, titles), 1):
        for j, row in enumerate(entries):
            value = row[i]
            if value is None:
                ax.annotate("unavailable", (j, .02), rotation=90, fontsize=7)
            else:
                ax.bar(j, value, width=.62, color=COLORS[row[0]])
                ax.annotate(f"{value:.4g}", (j, value), ha="center", xytext=(0, 4),
                            textcoords="offset points", fontsize=7.5)
        ax.set(xticks=range(len(labels)), xticklabels=labels, ylabel=title)
        ax.margins(y=.2)
        style(ax)
    return plot_save(root, fig, name, numeric, inputs, stopped, assumed=any(c["trial_id"] in ("G3", "G4") for c in stopped))


def fault_figure(root, cases):
    name = "figure_D_faults"
    numeric = root / "figures" / f"{name}.csv"
    fig, axes = plt.subplots(2, 1, figsize=(9.2, 6), sharex=True, layout="constrained")
    rows, inputs = [], []
    for case in cases:
        trial = case["trial_id"]
        paths = trial_files(root, trial)
        online = read_rows(paths["online_decisions"])
        inputs += [paths["online_decisions"], paths["receipts"], root / "evaluation" / f"{trial}.json"]
        request = case["metrics"]["request_step"] if case["metrics"] else None
        times, age, blocked = [], [], []
        for row in online:
            c = row["clock"]
            t, o = c["decision_time_s"], c["source_time_s"]
            value = None if o is None else 1e3 * (t-o)
            latched = request is not None and c["decision_step"] >= request
            rows.append((trial, c["decision_step"], t, c["source_step"], c["delivery_step"],
                         value, row["status"], row["advice"]["proposed_action"], latched))
            times.append(t)
            age.append(float("nan") if value is None else value)
            blocked.append(int(latched))
        if times:
            axes[0].plot(times, age, lw=1.5, color=COLORS[trial], label=trial)
            axes[1].step(times, blocked, where="post", lw=1.5, color=COLORS[trial], label=trial)
    csv_table(numeric, ["trial_id", "decision_step", "t_s", "sensor_source_step", "sensor_delivery_step",
                        "sensor_age_ms", "quality", "advice", "closure_stop_latched"], rows)
    axes[0].set(title="Assumed transport conditions and closing-inhibit latch", ylabel="Sensor source age (ms)")
    axes[0].axhline(40., color="0.4", ls=":", lw=.85, label="Frozen 40 ms cutoff")
    axes[1].set(ylabel="Closing inhibit", yticks=[0, 1], yticklabels=["unlatched", "latched"],
                xlabel="MuJoCo decision time (s)")
    for ax in axes:
        style(ax)
        ax.legend(frameon=False, fontsize=8)
    return plot_save(root, fig, name, numeric, inputs, cases, assumed=True)


def as_num(value, scale):
    return "—" if value is None else f"{value * scale:.5g}"


def advisory_wall_s(case):
    origin = case["request_origin"] or {}
    produced = (origin.get("clocks") or {}).get("e04_produced_monotonic_ns")
    if produced is None:
        return None
    written = case["receipts"]["first_write"]["wall_ns"]
    return (written - produced) / 1e9


def report(root, cases, figures):
    labels = {"G0": "同一组件在线影子", "G1": "预声明接触前停闭", "G2": "R0/E04 状态触发停闭",
              "G3": "30 ms 交付延迟（假设）", "G4": "成段丢样（假设）"}
    protocol = load(root / PROTOCOL)["evaluation"]
    path = root / "reports/SIM-E04-B-GRIP-01_夹指停止与保持结果.md"
    complete = all(x["verdict"] == "PASS" for x in cases)
    lines = ["# SIM-E04-B-GRIP-01 夹指停止与保持结果", "",
             "**" + ("全部既定工况的原组件停闭试验通过。" if complete else "各工况已按实际证据判定。") + "**", "",
             "对象是原 r27 固定闭合组件的尺寸盒体。封存轨迹来自隔离副本中原 a_physics_worker 的真实 MuJoCo 积分。", "",
             "| 试次 | 条件 | 实际物理步 | 判定 | 原守卫 |", "|---|---|---:|---|---|"]
    for case in cases:
        trial = case["trial_id"]
        guard = case.get("original_guard_and_bounds") or {}
        why = guard.get("original_error") or guard.get("original_termination") or "无试次"
        lines.append(f"| {trial} | {labels[trial]} | {case['physical_steps']} | {case['verdict']} | {why} |")
    lines += ["", "## 停止时间与保持", "",
              (f"左右侧速度绝对值与开口速率绝对值均 ≤{protocol['side_speed_m_s'] * 1000:g} mm/s，"
               f"连续满足 {protocol['dwell_s'] * 1000:g} ms，才确认停止。"
               f"从请求起评估 {protocol['stop_deadline_s']:g} s，停止确认后测量 {protocol['hold_s']:g} s。"),
              "实际开口取原碰撞网格沿夹持轴的间距。开口速率使用同时刻公开滑轴速度差，并独立核对两侧。阈值为本次仿真评价定义。", "",
              "| 试次 | 触发 | 建议到写入墙钟延迟 / ms | 请求至首次符合速度 / ms | 请求到停闭确认 / ms | 初始 1 s 最大额外闭合 / mm | 保持最大开口漂移 / mm | 原闭合参考恢复 |",
              "|---|---|---:|---:|---:|---:|---:|---|"]
    for case in cases:
        m = case.get("metrics")
        if m:
            origin = (case["request_origin"] or {}).get("cause") or case["receipts"]["request"].get("trigger_reason", "未记录")
            hold = m["hold_window"] or {}
            restore = "无" if m["held_reference_exactly_constant_through_terminal"] else "存在变化"
            lines.append("| " + " | ".join((case["trial_id"], origin, as_num(advisory_wall_s(case), 1e3),
                        as_num(m["request_to_stop_candidate_s"], 1e3), as_num(m["request_to_confirmed_stop_s"], 1e3),
                        as_num(m["maximum_extra_closing_m"], 1e3),
                        as_num(hold.get("max_abs_opening_drift_m"), 1e3), restore)) + " |")
    lines += ["", "冻结停止参考保留上一次实际写入的左右夹指位置。切换时参考数值可以相等，实际替换和保持由后续积分步和原执行者回读共同核对。",
              "建议产生到实际写入的墙钟时间与物理时间分别记录。写入可在同一仿真时刻内完成，新参考由随后第一个 2 ms 积分区间实际使用。",
              "逐试次指标 JSON 保留左右速度、跟踪误差、机械臂漂移、接触建立或丢失，以及可获得的故障和锁存事件。仿真接触真值仅用于独立评价。",
              "", "## 假设的传感延迟和丢样", ""]
    for case in cases[3:]:
        events = case.get("fault_latch_recovery_events") or []
        for event in events:
            t = event["time_s"]
            if event["event"] == "observation_fault":
                quality = event["quality"]
                active = "当时原闭合有效" if event["active_closure"] else "当时原闭合尚未启动"
                lines.append(f"- {case['trial_id']} 在 {t:.3f} s 记录观测状态 {quality}，{active}。")
            elif event["event"] == "observation_recovered_while_latched":
                lines.append(f"- {case['trial_id']} 在 {t:.3f} s 恢复有效观测，夹指保持锁存，原闭合参考没有恢复。")
    if not any(c["physical_steps"] for c in cases[3:]):
        lines.append("当前没有完成延迟或丢样实体推进记录。")
    lines += ["", "## 留证", "", f"生成 {len(figures)} 组 PNG、PDF 和数值源。外部视角按实际物理状态重建，仅供展示。", "",
              "[图表追溯清单](../figures/manifest.json) · [外部截图追溯清单](../screenshots/manifest.json)"]
    with path.open("x", encoding="utf-8") as handle:
        handle.write("\n".join(lines) + "\n")


def generate(root):
    cases = [load(root / "evaluation" / f"{tag}.json") if (root / "evaluation" / f"{tag}.json").is_file()
             else {"trial_id": tag, "physical_steps": 0, "verdict": "NOT_RUN"} for tag in TRIALS]
    for case in cases:
        gate_path = root / "evaluation" / f"{case['trial_id']}_gate.json"
        if case["physical_steps"] and (not gate_path.is_file() or not load(gate_path)["passed"]):
            case["verdict"] = "FAIL" if gate_path.is_file() else "UNVERIFIED"
    physical = [case for case in cases if case["physical_steps"]]
    stopped = [case for case in physical if case["metrics"]]
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10, "pdf.fonttype": 42})
    figures = [curve_figure(root, physical)] if physical else []
    if stopped:
        figures += [timeline_figure(root, stopped), metric_figure(root, stopped)]
    if any(c["trial_id"] in ("G3", "G4") for c in physical):
        figures.append(fault_figure(root, [c for c in physical if c["trial_id"] in ("G2", "G3", "G4")]))
    write_json(root / "figures/manifest.json", {"figures": figures, "configuration": ref(root, root / PROTOCOL)})
    report(root, cases, figures)
    print(f"{len(figures)} traced figures and evaluation report saved")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    generate(parser.parse_args().root.resolve(strict=True))
