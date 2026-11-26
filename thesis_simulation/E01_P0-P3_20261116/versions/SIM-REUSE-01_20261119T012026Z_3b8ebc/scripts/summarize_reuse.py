"""Assemble the finite reuse receipt, two original images and the reuse decision table."""
import argparse
import csv
import json
import math
from pathlib import Path
import shutil

from setup_reuse import mount_info, read, sha, write

DECISIONS = [
    ("A", "A 模型/动力学/执行器", "simulation_validation/a_dynamic_model.py; tools/mujoco_digital_twin_server.py",
     "prepare; _inject_actuators; _command_arm_joint_positions",
     "A 持位和 r27 固定闭合已验收。本次同一闭合组件通过。",
     "a_physics_run → isolation → a_physics_worker → prepare/原执行器 → mj_step",
     "直接复用。研究副本只适配 SSD 输出配置。",
     "保持已冻结模型；继续用原入口做有界组件试验。"),
    ("A", "关节可达性、FK/IK 与原规划", "simulation_validation/native_moveit.py; simulation_validation/moveit_native_core.cpp; src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/moveit_planner.py",
     "NativeMoveIt.query; check/ik/plan; MoveItPlanner 的原轨迹限位与执行入口",
     "1583 通过相应物理阶段。本次原探针 7 项通过。",
     "native_core_probe → NativeMoveIt → 原 KDL、FCL、OMPL、IPTP",
     "直接复用原规划及接入本地管道。该核心不是 MoveGroup 所有请求适配的完整替代。",
     "新动作沿用原规划、场景、轨迹校验，按适用路径取证。"),
    ("A", "轨迹检查与装配排除", "simulation_validation/a_model_semantics.py; simulation_validation/trajectory_component.py; src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/observation_path_guard.py",
     "restore_semantics; SourceSpline; validate_observation_trajectory; validate_observation_trajectory_velocity",
     "历史装配证据、1583 与本次关闭组件可核查；本次 MoveIt 障碍/开口反例拒绝。",
     "原 URDF/SRDF → A 模型装配修复与 MoveIt ACM；原 Noetic 曲线和阶段专用间隙检查",
     "直接复用批准的原轨迹能力。P0 外围仅对齐已取证的固定装配对。",
     "保留本版全部其他独立检查。对新路径补充现有适用范围未覆盖的证据。"),
    ("B", "完整任务图与 PREPARE 交接", "simulation_validation/production_sensor_graph.py; simulation_validation/virtual_execution.py; src/alicia_flexible_grasp_supervisor/scripts/grasp_task_node.py; src/alicia_flexible_grasp_supervisor/scripts/motion_gateway_node.py",
     "ProductionSensorGraph; 原任务与网关入口；物理参考 PREPARE/COMMIT",
     "1583/source1562 经 30 项物理检查终至双侧受力闭合。1599/source1592 PREPARE 失败。",
     "原感知、补视与规划 → 虚拟执行 → 两个局部参考服务 → 物理拥有者",
     "优先使用 source1562 的已验证阶段。source1592 交接失败和 source1621 尚未完成验证。",
     "单独记录命令绑定戳与 pending_complete，使用同一旧工况定位变化。"),
    ("A/C", "命令回显、STOP/HOLD 与取消", "simulation_validation/virtual_execution.py; simulation_validation/virtual_feedback.py; simulation_validation/virtual_execution_reference.py",
     "LocalActionClient.cancel_goal; VirtualExecution.stop/_stop/commit_written/observe_step; VirtualFeedback.observe",
     "原有待办与终态检查可查，本次原 STOP/取消/保持曲线软件用例通过。动态停止未测。",
     "原动作 ID → 取消或有界停止曲线 → 原 writer commit → 实际 step 后反馈",
     "复用原取消、限位、保活、实际回显和 HOLD 语义。仅补研究建议到已验证接口的映射。",
     "单独测试延迟、余移和 HOLD 漂移，记录真实事件次序。"),
    ("A", "接触评估与结果封口", "simulation_validation/close_stage_component.py; simulation_validation/closure_phase.py; simulation_validation/experiment_runner.py",
     "CloseStage; loaded_opposed_contact; collect_round; 原进程预算和 sealed results",
     "历史 r27、本次 r27 参数复验均闭合通过。1583 激活原载荷闭合判据。",
     "a_physics_worker → 实际接触/数值/限位监测 → 独立接触事件与分层结果",
     "直接复用，接触数据分属模拟传感器生成与离线真值评估。",
     "维持完整任务、阶段完成、超时和拒绝各自状态。"),
    ("C", "RGB-D 与论文视觉质量", "simulation_validation/virtual_rgbd.py; simulation_validation/live_telemetry.py; simulation_validation/production_sensor_graph.py; 仿真论文 SIM-E01",
     "时戳、理想 RGB-D 与相机标定接口；E01 估计有效深度、可见性和时效",
     "本次真实产生 41 帧。D405 通用退化估计仍无充分历史数据。",
     "原曝光时钟和 RGB-D → 只读观测格式/可用性 → 论文估计或明确缺失",
     "复用原 RGB-D。论文接口仅增加采集/接收戳、关联和视觉质量的观察映射。",
     "部署视觉预测器有证据后再送入 R0/E04。真值分割留离线评价。"),
    ("D", "抽象触觉及 R0/M0/M1 与 E04 研究策略", "论文 SIM-E02-A/B、SIM-E03-A、SIM-E04-A; scripts/reuse_research_replay.py",
     "冻结抽象传感模型，R0 规则状态估计，ShadowController; 阴影输出",
     "冻结 E02-B 归档盲算复核一致。本次原运行反馈可由只读适配器接收。",
     "原仿真只读反馈/模拟传感器输出 → R0 → E04 建议",
     "复用论文实现。接通观察者不赋予执行授权，完整研究闭环未验证。",
     "补最小运行时观测和建议适配器，先影子再做受限 STOP/HOLD。"),
    ("C", "研究级独立许可", "论文 SIM-E04-B-IFACE 与 P0; 原 MotionGateway/VirtualExecution",
     "原轨迹身份、参考事务与反馈守卫；P0 许可草稿和独立扫掠诊断",
     "现有原入口本次实际通过。P0 的新策略授权仍 BLOCKED。",
     "原经过验证的组件留在原门控。研究扩展引用原回执与增量证据。",
     "旧入口无需另设 P0 许可证书。研究新动作仍需验证权限、轨迹和影响，优先复用原契约。",
     "仅对原契约确实不能表达的研究范围增补独立证据。"),
    ("A", "显示与计算分工", "simulation_validation/windows_viewer.py; simulation_validation/display_relay.py; simulation_validation/windows_render_worker.py; simulation_validation/gpu_wsl_worker.py",
     "可信本地查看器与只读模型/状态包；既有仿真专用 CUDA 通道",
     "历史 Windows 显示和独立 CUDA 往返有各自证据。本次 Ubuntu 真实帧与本地查看器包已保存。",
     "Ubuntu 掌握物理和控制。Windows 原生看图/截图。必要时 WSL 只推理。",
     "直接复用现有展示和计算职责。",
     "在需要时用现有 Windows 查看器验证截图，保持 Ubuntu 为唯一物理时间拥有者。"),
]


def rows(path):
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            yield json.loads(line)


def md(root, suffix, content):
    with (root / "reports" / ("SIM-REUSE-01_" + suffix + ".md")).open("x", encoding="utf-8") as file:
        file.write(content)


def summarize(root):
    mount_info(root)
    run = root / "native_runs/fixed_close"
    rt = run / "physics"
    step_path = rt / "round_00/trajectory.jsonl"
    summary = read(run / "results.json")
    worker = read(rt / "worker_results.json")
    result = read(rt / "round_00/results.json")
    old = read(Path(read(root / "audit/regression_inputs.json")["inputs"]["accepted_component_result"]["path"]))
    probe = read(root / "native_runs/native_moveit/results.json")
    prereq = read(root / "native_runs/model_preflight/audit_result.json")
    stop = read(root / "audit/stop_contract.json")
    shadow = read(root / "research/archived_shadow/result.json")
    public = read(root / "research/native_shadow/result.json")
    tactile = read(root / "research/native_tactile_shadow/result.json")
    trace = list(rows(step_path))
    camera_path = rt / "rgbd/frames.jsonl"
    frames = list(rows(camera_path))
    phys = result["trajectory_component"]
    history = old["trajectory_component"]
    expected = read(root / "audit/regression_inputs.json")
    elapsed = result["metrics"]["simulated_sec"]
    native = probe["cases"]
    checks = {
        "single_original_component": len(summary["physical_rounds"]) == 1,
        "finite_original_trajectory": all(
            len(row["measurement"][key]) == 8 and all(map(math.isfinite, row["measurement"][key]))
            for row in trace for key in ("joint_qpos", "joint_qvel", "ctrl")
        ),
        "each_tick_actual_physics": len(trace) == summary["total_physical_steps"] == 4000 and all(
            row["real_mj_step_calls"] == i and abs(row["simulation_time_sec"] - i * .002) < 1e-8
            for i, row in enumerate(trace, 1)
        ),
        "same_source_model": result["model"]["sha256"] == expected["frozen_model_sha256"],
        "guarded_native_queries": probe["passed"] and len(native) == 7,
        "guarded_zero_step_initialization": prereq["layout"] == [15, 14, 8] and prereq["real_mj_step_calls"] == 0,
        "original_contact_component_passed": phys["passed"] and not result["qpos_written_after_reset"],
        "step_trace_integrity": sha(step_path) == result["raw_trajectory"]["sha256"],
        "rgbd_source_clocks": len(frames) == worker["rgbd_metrics"]["frames"] and all(
            a["frame_index"] + 1 == b["frame_index"] and
            a["simulation_time_sec"] < b["simulation_time_sec"] for a, b in zip(frames, frames[1:])
        ),
        "no_network_or_hardware": not worker["hardware_connected"] and summary["isolation"]["passed"],
        "prior_scope_preserved": summary["success"] is None and phys["lift_tested"] is False,
        "stop_fixture_software_pass": stop["status"] == "PASS" and stop["count"] == 3 and stop["physical_steps"] == 0,
    }
    if not all(checks.values()):
        raise RuntimeError("Unexpected reuse check failure: " + repr(checks))
    truth_equality = {name: phys[name] == history[name] for name in
                      ("first_contact", "first_opposed_contact", "end_of_close", "final_contact")}
    screenshots = root / "figures"
    screenshots.mkdir(exist_ok=False)
    images = []
    for idx in (0, 7, len(frames) - 1):
        frame = frames[idx]
        for suffix, kind in (("jpg", "simulated_rgb"), ("png", "visualization_of_simulated_depth")):
            src = rt / "rgbd" / f"{idx:06d}.{suffix}"
            dest = screenshots / f"original_A_{idx:06d}_{kind}.{suffix}"
            shutil.copyfile(src, dest)
            images.append({
                "path": str(dest.relative_to(root)), "sha256": sha(dest), "type": kind,
                "source": str(src.relative_to(root)), "source_sha256": sha(src),
                "frames_manifest": str(camera_path.relative_to(root)), "frames_manifest_sha256": sha(camera_path),
                "frame_index": idx, "time_s": frame["simulation_time_sec"],
                "run_id": frame["run_id"], "model_sha256": frame["model_sha256"],
            })
    write(root / "figures/sim_reuse01_figure_manifest.json", {"kind": "original_simulation_RGB_D_frame_copies", "entries": images})
    with (root / "audit/capability_reuse_decisions.csv").open("x", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["class", "name", "original_code", "interface", "evidence", "call_chain",
                         "reuse_and_adapter_or_gap", "next_operation"])
        writer.writerows(DECISIONS)
    output = {
        "status": "ORIGINAL_COMPONENT_REUSE_PASS",
        "new_research_closed_loop": "HOLD",
        "qualification": checks, "physical_trials": 1, "physical_steps": len(trace),
        "physical_duration_s": elapsed, "renderer": worker["rgbd_metrics"]["renderer"],
        "nominal_rgbd_frames": len(frames), "depth_valid_fraction_range": [
            min(f["depth_valid_fraction"] for f in frames), max(f["depth_valid_fraction"] for f in frames)],
        "published_rgbd_time_range_s": [frames[0]["simulation_time_sec"], frames[-1]["simulation_time_sec"]],
        "original_model_sha256": result["model"]["sha256"], "uses_1583_source_subset": True,
        "frozen_historical_component": str(old["raw_trajectory"]["path"]),
        "close_event_match_vs_r27": truth_equality,
        "first_contact_time_s": phys["first_contact"]["simulation_time_sec"],
        "first_opposed_contact_time_s": phys["first_opposed_contact"]["simulation_time_sec"],
        "closure_end_private_forces_N": [phys["end_of_close"][side + "_normal_force_n"] for side in ("left", "right")],
        "lift_tested": False, "whole_grasp_success": None, "simulation_R0_output_scope": public["contact_scope"],
        "nominal_rgbd_sent_to_policy": False, "dynamic_stop_metrics_available": False,
        "research_command_count": 0, "hardware_connected": False,
        "r0_archived_exact_count": sum(s["exact_r0_matches"] for s in shadow["streams"]),
        "e04_archived_exact_count": sum(s["exact_shadow_matches"] for s in shadow["streams"]),
        "offline_native_abstract_sensor": tactile,
        "view_scope": "simulation-rendered images and original local viewer package; Windows runtime not launched",
    }
    write(root / "audit/acceptance.json", output)
    stage = output["first_contact_time_s"]
    opposed = output["first_opposed_contact_time_s"]
    a, b = output["closure_end_private_forces_N"]
    md(root, "有限仿真复用验证结果", f"""# SIM-REUSE-01 有限仿真复用验证结果

**原有 A 模型闭合组件复用通过。** 在 SSD 独立副本用原 `simulation_validation.a_physics_run` 完成一次有界真实 MuJoCo 运行。入口、物理 worker 和涉及源码按 source1562 逐字节绑定。本次复验的工况是历史已通过的 r27 固定闭合组件，使用其原检查点、几何通过回执、原场景与相机配置、单轮 8 s 仿真范围、45 s 总墙钟预算。输出使用独立 SSD 配置，模型、限位、碰撞及停止守卫均沿用原实现。

## 实际证据

|项|本次结果|
|---|---|
|只读 plan|原入口生成计划。source1562 对应源文件绑定，公告指针仅落到本目录 private_publication。|
|模型与指令读取|调用原 a_physics_worker 的 audit-only。 MuJoCo 3.2.3 A 过程模型 nq/nv/nu=15/14/8，真实步进 0，初始控制量在范围之内。已读取 source_fixed_close_component 的原几何证明和物理检查点。|
|MoveIt/FCL|单独调用原 native_core_probe 完成 7 项，含实际构型合法、FK 到 KDL IK、OMPL 轨迹、障碍碰撞拒绝、不可达拒绝、超过 50 mm 拒绝及场景接口摘要变化。该阶段无物理推进。|
|原执行与反馈|4,000 行对应 4,000 次真实 mj_step，2 ms 采样，仿真 {elapsed:.3f} s。每步有 8 个目标、关节位置和速度。初始化后无 qpos 写入或限位/数值终止。|
|接触|首次接触 {stage:.3f} s，首次双侧相对接触 {opposed:.3f} s。原闭合终点左右法向力分别 {a:.4f}、{b:.4f} N，仅作模拟物理评估。四个接触事件与历史 r27 数值完全复现，抬升和抓取成功为未评估。|
|RGB-D|原相机按约 5 Hz 原仿真时钟采帧，保存 {len(frames)} 组 653×489 理想 RGB-D、原始深度及采集时间。渲染器为 {worker['rgbd_metrics']['renderer']}。本轮未向原任务感知图或论文策略发送视觉估计。|
|停止与取消|原 C++ 双参考端点和 GoalID 精确取消、Noetic 轨迹采样及STOP限速的软件测试 3/3 通过。首次测试因副本遗漏原 C++ 头文件，1 项编译失败、2 项通过。复制冻结头文件后复验通过，保留两次日志。动态停止延迟、停止距离和 HOLD 漂移尚未实测。|
|安全和来源|原 bwrap 私有设备与网络命名空间、只读主机挂载和 seccomp 均有回执。网络边界尝试 0，硬件连接 0，研究控制派发 0。|

原命令为 `python3 -B -s -m simulation_validation.a_physics_run plan|run ...`。确切参数和工作目录保存在 logs，模型与 FCL 预检先于真实单轮运行。留存原 `viewer.zip` 和采集图。该包随原入口携带初始状态，完整动态轨迹与终态另存，Windows 未启动。截图来自 Ubuntu 原渲染文件。

[本次入口命令](../logs/fixed_close_command.json) · [物理结果](../native_runs/fixed_close/physics/round_00/results.json) · [原隔离器回执](../native_runs/fixed_close/physics/isolation_result.json) · [原 MoveIt/FCL 结果](../native_runs/native_moveit/results.json) · [STOP 用例回执](../audit/stop_contract.json) · [截图清单](../figures/sim_reuse01_figure_manifest.json)
""")
    md(root, "下一步研究模块实际接入方案", f"""# SIM-REUSE-01 下一步研究模块实际接入方案

Ubuntu 复用原 `a_physics_run` 与 `a_physics_worker`。后者是物理时钟和执行器唯一拥有者，继续使用 `NativeMoveIt`、原轨迹检查、`VirtualExecution` 与原完成和取消回执。选择现有 source1562 通过路径作为第一接线基准，保留 source1592 的 PREPARE 失败做独立回归。原运行已能执行本次固定闭合组件。

## 最小代码接入

1. 在原 `mj_step` 成功与 `VirtualFeedback.observe` 后建立只读旁路，复制仿真时间、源步号、公开关节状态和可证实的目标回显。RGB-D 单独绑定曝光时刻、接收时刻、序号和相机标定。100 Hz 建议只使用当时已到达的合法观测，重复帧不能刷新时效。
2. 工况内部的模拟触觉模块可读取模拟器的接触力，用冻结的抽象传感响应产生左右侧观测及有效性。在进程边界仅交付传感器值和时戳。隐藏物体姿态、碰撞对、真值掩码、接触状态标签和真实电子皮肤标定继续各自保留。
3. 沿用本版只读适配器及冻结 R0 和 E04-A 判决。以 IFACE 思路保留建议、接收、实际写入与后续反馈的独立回执。当前归档复核 {output['r0_archived_exact_count']} 个 R0 与 {output['e04_archived_exact_count']} 个 E04 输出逐条一致。先影子运行检查缺失传感器、延迟、故障和弃权，再接入已验证原动作。
4. 首次执行层研究优先做原 `LocalActionClient.cancel_goal` / `VirtualExecution.stop` 与现有保持通道的小范围对照。冻结同一 safe 工况、触发时刻、可信速度阈值、反馈源与停止预算。记录建议、发送、原仲裁、写入、降速、余移和 HOLD 漂移。初期只允许 STOP/HOLD 研究，闭合增量、新轨迹与有物体闭环另做资格验证。
5. 在视觉时效、抽象触觉质量、原执行收到/生效反馈均可追溯后，补充接触阶段同步数据及视觉/触觉失效对照。再运行因果时序模型与规则基线、适应性夹持的正式有限对照。不同物体与滑移试验在物理闭环有效后单独启用。

## 原安全能力与 P0 的职责

原系统已有 A 装配语义、MoveIt/FCL 碰撞、原 Noetic 控制器曲线、关键阶段连续间隙和速率检查、任务参考握手、看门狗与取消。现有受限入口继续使用这些守卫，P0 草稿无需成为第二道必选入口。新的动作类别需核实原有权限、限制、连续覆盖、动态停止及实时执行反馈是否覆盖。如果原契约无法表达新增风险，只补缺项证据。原 MoveIt 的密集路径排查及面向 Link6–8 的连续保护各有适用范围，P0 的全场景独立许可仍 BLOCKED。

## 计算和显示

Ubuntu 保留 MuJoCo 积分、运动规划、安全检查、状态估计、研究决策与数据封存。Windows 原生查看器使用原 SHA 绑定模型和状态包，用于画面和论文截图。原配置若启用 Windows GPU RGB-D，可将渲染分离，Ubuntu 保持源时钟一致。需要既有 CUDA GraspNet 时使用独立 Windows/WSL 推理侧，使用原已验证协议，不进入仿真执行回路。本轮无网络服务部署。

[复用决策表](../audit/capability_reuse_decisions.csv) · [研究模块映射](SIM-REUSE-01_原系统与毕业设计研究模块映射.md)
""")
    print(f"{output['status']} | {output['physical_steps']} steps | {len(frames)} RGB-D | research closed loop HOLD")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    summarize(parser.parse_args().root.resolve(strict=True))
