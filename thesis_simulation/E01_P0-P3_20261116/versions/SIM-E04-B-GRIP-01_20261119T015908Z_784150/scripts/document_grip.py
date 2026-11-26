"""Archive trial-level interpretation and independent contact diagnostics."""
import argparse
import csv
import json
from pathlib import Path
import platform
import sys

from grip_release import CONFIG, ORDER, PART, dump, load, sha, stored


def lines(path):
    with path.open(encoding="utf-8") as f:
        yield from (json.loads(line) for line in f)


def report(root, name, content):
    path = root / "reports" / ("SIM-E04-B-GRIP-01_" + name + ".md")
    with path.open("x", encoding="utf-8") as handle:
        handle.write(content)


def contacts(root):
    records = {}
    path = root / "evaluation/contact_truth.csv"
    with path.open("x", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow(("trial_id", "run_id", "step", "simulation_time_s", "evaluation_left_in_compression",
                    "evaluation_right_in_compression", "evaluation_left_force_n", "evaluation_right_force_n"))
        for trial in ORDER:
            data = root / "runs" / trial / "physics/round_00/trajectory.jsonl"
            if not data.is_file():
                continue
            for row in lines(data):
                totals = {"Link7": 0.0, "Link8": 0.0}
                for item in row["measurement"]["contact_pairs"]:
                    for site in totals:
                        if ({item["body1"], item["body2"]} == {site, "diagnostic_target"}
                                and item["distance_m"] <= 0 and item["normal_force_n"] > 1e-6):
                            totals[site] += item["normal_force_n"]
                w.writerow((trial, row["run_id"], row["real_mj_step_calls"], row["simulation_time_sec"],
                            totals["Link7"] > 0, totals["Link8"] > 0, totals["Link7"], totals["Link8"]))
            records[str(data.relative_to(root))] = sha(data)
    dump(root / "evaluation/contact_truth_source.json", {
        "artifact": str(path.relative_to(root)), "sha256": sha(path), "source_files_sha256": records,
        "scope": "offline simulation-only diagnostics; never an R0/E04 input",
        "cutoff_n": 1e-6, "distance_at_most_m": 0,
    })


def collect(root):
    summaries = {}
    for trial in ORDER:
        event = root / "evaluation" / (trial + ".json")
        gate = root / "evaluation" / (trial + "_gate.json")
        if not event.is_file():
            physics = root / "runs" / trial / "physics"
            rr = physics / "round_00/results.json"
            started = physics.exists()
            summaries[trial] = {"status": "FAIL_OR_INCOMPLETE" if started else "NOT_RUN",
                                "physical_steps": load(rr)["metrics"]["physical_steps"] if rr.is_file() else 0,
                                "reason": load(rr)["termination"] if rr.is_file() else None}
            continue
        value = load(event)
        if not value.get("runtime_summary"):
            summaries[trial] = {"status": value["verdict"], "physical_steps": value.get("physical_steps", 0)}
            continue
        past = root / "evaluation" / ("offline_" + trial) / "online_offline_match.json"
        recompute = load(past) if past.is_file() else {}
        source = root / "runs" / trial / "physics/research/observer_summary.json"
        raw_observer = load(source) if source.is_file() else {}
        metric = value["metrics"]
        flags = value["original_guard_and_bounds"]
        rr = load(root / "runs" / trial / "physics/round_00/results.json")
        start = value.get("request_origin") or {}
        clock = start.get("clocks") or {}
        writer = (value["receipts"].get("first_write") or {})
        wall = None
        if clock.get("e04_produced_monotonic_ns") is not None and writer.get("wall_ns") is not None:
            wall = (writer["wall_ns"] - clock["e04_produced_monotonic_ns"]) / 1e9
        summaries[trial] = {
            "status": "PASS" if gate.is_file() and load(gate)["passed"] else "FAIL",
            "run_id": value["run_id"], "model_sha256": value["model_sha256"],
            "physical_steps": value["physical_steps"], "wall_timing_s": load(root / "logs" / (trial + "_run_exit.json"))["wall_s"],
            "original_guard_termination": flags["original_termination"],
            "original_stability_guard_qualified": rr["stability_qualified"],
            "original_positive_closure_result": flags["original_stage_component_passed"] if trial == "G0" else None,
            "original_arm_target_unchanged": flags["arm_target_unchanged"],
            "max_measured_arm_range_rad": max(flags["arm_joint_range_during_run_rad"]),
            "native_isolation_passed": flags["native_isolation_passed"],
            "observer_counts": raw_observer.get("counts"), "observer_wall_s": raw_observer.get("observer_synchronous_wall_s"),
            "online_offline_match": {k: recompute.get(k) for k in ("status", "rows", "exact_online_r0",
                                     "exact_online_advice", "prefix_exact_matches", "prefix_advice_exact_matches")},
            "trigger_reason": start.get("cause"), "first_process_wall_s_from_e04_to_write": wall,
            "first_reference_applied_step": writer.get("next_integration_step"),
            "request_time_s": metric["request_time_s"] if metric else None,
            "confirmed_stop_delay_s": metric["request_to_confirmed_stop_s"] if metric else None,
            "stop_candidate_delay_s": metric["request_to_stop_candidate_s"] if metric else None,
            "additional_closure_m": metric["maximum_extra_closing_m"] if metric else None,
            "hold_drift_m": (metric.get("hold_window") or {}).get("max_abs_opening_drift_m") if metric else None,
            "first_contact_step_evaluation_only": flags["first_finger_contact_step_offline_only"],
            "first_bilateral_step_evaluation_only": flags["first_bilateral_step_offline_only"],
            "contact_sides_at_stop_request_evaluation_only": metric["contact_sides_present_at_request_offline_only"] if metric else None,
            "contact_sides_at_confirmation_evaluation_only": metric["contact_sides_at_confirmation_offline_only"] if metric else None,
            "contact_loss_step_evaluation_only": metric.get("contact_loss_after_request_first_step_offline_only") if metric else None,
            "fault_latch_recovery_events": value["fault_latch_recovery_events"],
        }
    return summaries


def main(root):
    stored(root)
    cases = collect(root)
    count = sum(1 for row in cases.values() if row["physical_steps"])
    passed = sum(row["status"] == "PASS" for row in cases.values())
    all_pass = passed == len(ORDER)
    evaluation = root / "evaluation"
    dump(evaluation / "acceptance.json", {
        "status": "PASS_LIMITED_R27_SIMULATION" if all_pass else "PARTIAL_OR_BLOCKED",
        "scope": "simulation-derived abstract tactile r27 component object",
        "executed": count, "passed": passed, "trials": cases, "full_scene_permit": "BLOCKED",
        "hardware_connected": False, "calibrated_skin": False, "grasp_success": None, "slip_tested": False,
        "max_allowed_trials": 6, "repetition_or_tuning": False, "production_or_previous_artifacts_written": False,
    })
    contacts(root)
    baseline = load(root / "source/execution_manifest.json")
    report(root, "接口实现与变更说明", f"""# SIM-E04-B-GRIP-01 接口实现与变更说明

本轮基于 SIM-REUSE-01 的 source1562 固定闭合入口。通过原 `a_physics_run` 和内核隔离运行同一历史 r27 盒体工况。{baseline['unpatched_inherited_files']} 个继承的执行源保持字节一致。三处 Python 补丁使用实际差异与前后哈希登记。研究副本的存储配置只变更研究输出根，设备 UUID 和原存储验证器保持原样。

原固定闭合的准备与闭合分别为 400 步。现有机械臂 STOP 和 GoalID 取消只处理手臂参考。独立夹指插值没有可复用的现成停止接口。本轮适配器绑定原 r27 曲线证据、当前运行、活动相位和确切已完成步。传入错误身份、迟到、冲突或重复请求均不会重新进入闭合。适配器从原执行者的最后一次实际写入取得双指参考，只能接管同一合法闭合曲线并保持已应用参考。每步校验上下限、原来单调闭合参考的范围、左右反向符号及六轴原目标一致性。

接受 STOP 后原闭合曲线从下一次指令选择起停止调用。研究模块只返回选定参考。原 worker 独占目标写入及 mj_step，反馈与已写入目标逐步配对。位置参考接管与数值差别独立记录，接管当下沿用上一次数值，同一步与 G0 的自然闭合参考对比确认两分支确实不同。未直接写状态、限位或外力。

停止后的阶段保留原位置、数值、力、支撑、碰撞和看门狗检查。原 CloseStage 的正向闭合完成判据属于让原曲线跑到底的试次。中断时另记 interrupted，不将缺少预期对侧接触等同碰撞，也不把中断写成原闭合成功。对实际丢失接触照实记录。P0 全场景独立许可继续 BLOCKED，未扩大任何碰撞排除。

[原入口指令](../source/archived_fixed_close_command.json) · [补丁与执行清单](../source/execution_manifest.json) · [冻结协议](../configs/protocol.json)
""")
    totals = sum((s.get("online_offline_match") or {}).get("exact_online_r0") or 0 for s in cases.values())
    summed_count = sum((s.get("online_offline_match") or {}).get("rows") or 0 for s in cases.values())
    values = ["|试次|实际步进|在线决策|R0 / E04 逐条相符|前缀相符|在线同步处理墙钟 s|",
              "|---|---:|---:|---:|---:|---:|"]
    for trial, row in cases.items():
        match = row.get("online_offline_match") or {}
        wall = row.get("observer_wall_s")
        values.append(f"|{trial}|{row['physical_steps']}|{match.get('rows', '—')}|{match.get('exact_online_r0', '—')} / {match.get('exact_online_advice', '—')}|{match.get('prefix_exact_matches', '—')}|{wall:.4f}|" if wall is not None else
                      f"|{trial}|{row['physical_steps']}|—|—|—|—|")
    report(root, "在线因果链验证", f"""# SIM-E04-B-GRIP-01 在线因果链验证

原执行者每 2 ms 实际积分。完成这一步后，原 worker 通过 mj_forward 在步后状态重算接触和力，前一积分区间写入的 ctrl 仍有效。记录的力是该步后状态的接触重算量。它没有被当作区间内的接触冲量。原守卫通过后读取公开关节反馈，每五步产生一次 100 Hz 观测并在物理进程内按序运行研究旁路。第 0 步缺观测。

原始力和碰撞对仅用于仿真侧生成和单独离线评价。控制估计接口只收到左右抽象值、质量、源/交付时钟及公开机器人反馈。触觉使用封存 SIM-E02-A 变换。R0 使用封存源函数，E04 使用原 ShadowController。视觉目标定位保持不可用。延迟或丢样只作用于独立交付调度。观测重用沿用原源时钟，年龄按当前决策时刻重算。

在线采样、交付、R0 和 E04 各有时戳。后续离线重算只读取封存观测分区。独立批量执行冻结 R0 和 E04 检查全序列及前缀。物理窗口按原时钟，原 worker 同步等待观察者计算。表中墙钟用进程单调时钟测量，未开展实时性能验收。

{chr(10).join(values)}

在线与离线 R0 相符 {totals}/{summed_count}。本轮原始物理轨迹、研究公开反馈、原始抽象采样、实际交付、在线建议和原执行回执分别保存在 runs 对应试次。各试次重算的完整结果保存在 evaluation/offline_G*。

[试次验收和时钟](../evaluation/acceptance.json) · [物理接触独立评价](../evaluation/contact_truth.csv)
""")
    state_rows = ["|试次|阶段结论|真实 MuJoCo 步|执行原因或未执行原因|", "|---|---|---:|---|"]
    for trial, row in cases.items():
        reason = row.get("trigger_reason") or row.get("reason") or ("在线影子" if trial == "G0" else
                  "依赖门未通过" if row["status"] == "NOT_RUN" else "参见守卫及回执")
        state_rows.append(f"|{trial}|{row['status']}|{row['physical_steps']}|{reason}|")
    report(root, "失败与局限", f"""# SIM-E04-B-GRIP-01 失败与局限

{chr(10).join(state_rows)}

保留正向闭合与停闭实验各自的结果语义。G3 和 G4 是仿真假设的交付条件。启动期缺触觉时只能等待原闭合是否实际活跃再判断是否需要中断。G4 若因过期停止，执行端的监督锁存独立于 E04 的拒绝新运动。观测恢复不刷新旧样本时间，也不会恢复已中断的旧曲线。

腕部 RGB-D 仅用于原相机记录。本场景无通过验证的物体定位输出。外部截图是按实测仿真状态静态重绘的展示视角。样件为 r27 原组件盒体。真实电子皮肤标定状态、P0 全场景安全许可和正式研究对照保持原边界。本轮的时间与位移只对实际冻结模型、阈值和工况有效。抬升、稳定抓持、滑移和新物体泛化未评估。

[各试次原保护与评价](../evaluation/acceptance.json) · [冻结配置](../configs/protocol.json)
""")
    report(root, "复现命令", f"""# SIM-E04-B-GRIP-01 复现命令

封存版本可直接核验，生成输出时使用新的 SSD 独立版本。真实推进继续使用原隔离入口。主机无 bwrap 私有命名空间时中止，原 45 秒墙钟、8 秒仿真上限和原看门狗保持生效。

```bash
cd '{root}'
sha256sum -c --quiet SHA256SUMS
# 以下命令为新建独立复现目录时的流程。
python3 -B scripts/grip_release.py --root "$new_run" initialize
# 把本版 scripts、tests 及三个 grip01_*.py 研究模块复制到新版本相同位置。
python3 -B "$new_run/scripts/install_hooks.py" --root "$new_run"
python3 -B "$new_run/scripts/grip_release.py" --root "$new_run" freeze
bash "$new_run/scripts/run_grip_steps.sh" "$new_run" G0 G1 G2 G3 G4
python3 -B "$new_run/scripts/report_grip01.py" --root "$new_run"
python3 -B "$new_run/scripts/document_grip.py" --root "$new_run"
```

每个阶段 plan、run、环境和工作目录保存在 logs。只有前序阶段通过，下一物理试次才能启动。复算脚本只读取原运行产物，输出目录需新建。截图由 `render_grip01.py` 从已有状态读取，使用项目内 MuJoCo 3.2.3 依赖，无步进。数值结果和论文图附数据源与 SHA-256。Windows 可以用既有查看器展示实际归档状态。本轮未启动 Windows。

[原计划与命令目录](../logs) · [执行与补丁身份](../source/execution_manifest.json)
""")
    dump(root / "source/environment.json", {
        "python": sys.version, "platform": platform.platform(), "mujoco": "3.2.3",
        "original_launch_environment": load(root / "source/archived_fixed_close_command.json")["environment"],
        "worktree": str(root / PART), "protocol_sha256": sha(root / CONFIG),
    })
    print(f"{passed}/{count} physical trial gates, {summed_count} observer ticks and contact truth segregated")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    main(parser.parse_args().root.resolve(strict=True))
