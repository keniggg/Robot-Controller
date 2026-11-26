"""Summarize the measured no-motion checks and preserve the commissioning gate."""
import argparse
import importlib.metadata
from pathlib import Path

from study_p0 import check_root, load, require, save


def markdown(root, filename, content):
    with (root / "reports" / ("SIM-E04-B-P0_" + filename + ".md")).open("x", encoding="utf-8") as handle:
        handle.write(content)


def main(root):
    check_root(root)
    model = load(root / "results/model_constraint_audit.json")
    kin = load(root / "kinematics/scenario_result.json")
    col_scope = load(root / "collision/frozen_scene_audit.json")
    fixture = load(root / "collision/software_fixture_traces.json")
    certificate = load(root / "results/certificate_preflight.json")
    evidence = load(root / "certificates/preflight_evidence.json")
    col = evidence["collision"]
    dyn = load(root / "results/dynamics_analysis.json")
    p1 = load(root / "configs/p1_stop_plan.json")
    src = load(root / "audit/no_actuation_source_audit.json")
    receipts = [load(path) for path in sorted((root / "audit").glob("runtime_*.json"))]
    good = [r for r in receipts if not r["barred_api_or_hardware_attempts"] and not r["errors"]]
    require(src["status"] == "PASS" and len(good) >= 4, "Incomplete no-actuation evidence")
    tests = [r for r in good if r["unittest"] is not None]
    require({r["stage"] for r in tests} == {"test_kinematics", "test_collision", "test_certificates"},
            "Required test suites missing")
    case_count = sum(r["unittest"]["run"] for r in tests)
    test_issues = sum(r["unittest"][k] for r in tests for k in ("failures", "errors", "skipped"))
    counts = col_scope["coverage"]["pair_counts"]
    middle = fixture["cases"]["middle_penetration"]
    t = middle["result"]["witness"]["time_s"]
    endpoints = [x * 1000 for x in middle["endpoint_signed_clearance_m"]]
    require(model["status"] == "PASS_frozen_model" and kin["status"] == "PASS" and not test_issues,
            "Static evidence incomplete")
    require(col["status"] != "PASS" and dyn["status"] == certificate["status"] == "BLOCKED",
            "P0 cannot authorize closed loop")
    require(certificate["software_cases_passed"] == certificate["software_cases_total"],
            "Certificate fixture review incomplete")
    require(model["physics_step_count"] == model["actuator_control_write_count"]
            == model["actuator_target_write_count"] == model["hardware_communication_count"] == 0,
            "Frozen model audit exceeded static scope")
    require(all(x > 0.0 for x in endpoints) and middle["result"]["witness"] is not None,
            "Midpath fixture lacks valid interior collision evidence")
    blocked_witness = col.get("witness")
    release = {
        "status": "BLOCKED",
        "physical_closed_loop": "HOLD",
        "model_audit": model["status"],
        "kinematics_status": kin["status"],
        "frozen_scenario_continuous_collision_status": col["status"],
        "frozen_scenario_collision_witness": blocked_witness,
        "dynamics_status": dyn["status"],
        "motion_certificate_generation": certificate["motion_certificate_generation"],
        "issued_positive_motion_certificates": certificate["physical_positive_motion_certificates"],
        "p1_ready": False,
        "p1_plan_status": p1["plan_status"],
        "archived_robot_state_count": model["archived_public_state_count"],
        "workspace_static_sample_count": load(root / "kinematics/workspace_samples.json")["sample_count"],
        "kinematics_static_call_count": model["static_kinematics_calls"],
        "enumerated_geometry_pair_counts": counts,
        "endpoint_safe_midpath_fixture": {"endpoint_clearance_mm": endpoints, "detected_witness_time_s": t},
        "unittest_count": case_count,
        "certificate_mutation_cases": certificate["software_cases_passed"],
        "software_fixture_physical_trials": 0,
        "mj_step_calls": 0, "data_ctrl_writes": 0, "actuator_target_writes": 0,
        "hardware_communications": 0,
        "guarded_runtime_receipts": [r["stage"] for r in good],
    }
    save(root / "results/acceptance.json", release)
    save(root / "audit/python_runtime_packages.json", {
        name: importlib.metadata.version(name) for name in ["matplotlib", "numpy", "Pillow", "scipy"]
    })
    markdown(root, "独立运动许可预验收报告", f"""# SIM-E04-B-P0 独立运动许可预验收报告

**最终验收 BLOCKED。物理闭环和 P1 均为 HOLD，正向运动许可生成 unavailable。** 独立运动学在冻结模型和公开状态上通过。碰撞模块能给出限定场景内的扫掠间隙下界和失败见证。冻结场景几何完整性、动态约束和在线执行反馈仍缺充分证据。

## 十一项验收

|问题|结论与证据|
|---|---|
|1. 独立运动学是否可用|离线可用。独立六变换 FK 与静态 MuJoCo FK 交叉核对。冻结路径最大位置差 {kin['max_fk_reference_position_error_m']:.3g} m，最大姿态差 {kin['max_fk_reference_rotation_error_rad']:.3g} rad，保存有限差分 Jacobian 和奇异位形抽样诊断。目标来源为 scenario_config_target。公开样本共 {model['archived_public_state_count']} 份。|
|2. 连续碰撞是否可靠|已实现有适用条件的保守间隙下界和自适应区间检查，冻结场景结果为 {col['status']}。间隙、超时和未知数据均由独立检查记录。支撑环境缺项与已建模排除项需单独审查。|
|3. 中间碰撞是否漏检|端点测试对软件用例给出 {endpoints[0]:.1f}、{endpoints[1]:.1f} mm 间隙，扫掠检查在 t={t:g} s 报告见证。该用例说明端点法会漏检。这里的拒绝规则不能外推为任意场景都无漏检。|
|4. 是否有可信速度|没有签发可用的关节速度、加速度、指爪速率、跟踪误差或动态停止界。历史速度和旧静定判据只保留其原用途。|
|5. 开口与机械限位|位置参考差范围 0–50 mm，关节代数差范围 0–100 mm，50.1 mm 属历史守卫。重新计算三份封存姿态中的碰撞网格投影间距。|
|6. 100 Hz 与 500 Hz 怎么衔接|未来接口拟在名义相位锁定下每次许可参考覆盖五个 2 ms 周期。约 15 Hz 状态在其间不能补充新的独立反馈。见动力学分析。|
|7. 许可可否独立生成|已经由独立检查代码生成带证据的非授权预验收记录，正向许可签发仍不可用。|
|8. 绑定了哪些对象|绑定模型包、场景、公开起始状态、目标、动作类型、范围、带时间的路径、检查代码和各证据。SHA-256 用于内容完整性和追溯。|
|9. 到期是否拒绝|到期边界走 certificate_expired。{certificate['software_cases_passed']} 个软件场景覆盖正确记录、内容变化、过期及必要输入缺失。无正向许可。|
|10. 是否可做无物体 STOP 试验|目前 HOLD。A–F 已设计，物理试次为 0。|
|11. 还需要哪些证据|补足场景支撑和安装面，审核必要接触及排除对、几何与跟踪不确定性和连续覆盖。核定保守的速度与加速度界，确定实时反馈时序、受信签发和最小动态停止试验包络。|

## 执行与归档

冻结模型见证位于起始点。独立检查纳入了 MuJoCo 原场景主动排除的 base_link 与 Link1 接合对，该对凸几何在起点按静态距离查询重叠约 12.60 mm。需要审查装配设计与排除证据，原标记保持不变。这个结果的适用范围是冻结凸几何查询。

{case_count} 项独立软件单测通过。真实 MuJoCo 调用仅用于静态模型、运动学或碰撞几何查询。运行守卫与源码审计记录物理步进、执行器目标写入、ctrl 写入与硬件通信均为 0。碰撞用例、证书变更用例和 P1 设计各自有独立来源。八张图保存数值源、绘图脚本和生成配置。具体文件和哈希见发布清单。

[模型与执行器约束复核](SIM-E04-B-P0_模型与执行器约束复核.md) · [连续碰撞检查](SIM-E04-B-P0_连续碰撞检查报告.md) · [速度与动态约束](SIM-E04-B-P0_速度与动态约束分析.md) · [P1 动态停止试验方案](SIM-E04-B-P0_P1动态停止试验方案.md)
""")
    markdown(root, "P1动态停止试验方案", """# SIM-E04-B-P0 后续 P1 无物体动态停止方案

**当前 HOLD，试次为 0。** 将来须由用户明确启动 P1，从固定无物体场景开始。P0 未给出可执行速度、动作范围或停止阈值。

## 进入动态阶段前必须具备的证据

固定无物体场景、目标自由体处置和模型版本后绑定场景散列。先核对桌面、支撑、安装部以及每一对几何覆盖与排除项，提供可验证的位姿误差与跟踪管道余量。由独立运动学、扫掠检查及经过审查的最小调试包络给定关节和夹爪位移、速度、加速度、终止条件以及失控可达范围。使用可信在线签发者与真实状态绑定，验证执行反馈、时钟、超时和恢复路径。本方案所有未冻结的数值留空。

## 分阶段验收

|阶段|内容|转入下一阶段的证据|
|---|---|---|
|A 初始静态|锁定场景和初始关节读数。核对 FK、端点和预备的限位、几何对、空回执及看门狗。|场景版本、静态间隙、时钟校核和无运动撤销链的记录。|
|B 单关节|仅对经独立许可的一个关节给定受限的小位置参考变化。|参考生效、状态开始响应、峰值速度和误差均有独立时间戳，且在事先冻结的界内。|
|C STOP|在获准的受限轨迹上，由预定相位触发 STOP，并保留异常终止分支。|STOP 接收到稳定低速的时间，及各轴剩余位移和全过程间隙。|
|D HOLD|停止稳定后执行单独获准的固定参考保持。|保持期间位置漂移、参考误差及反馈有效性。|
|E 夹爪|夹指全部安全几何重新审查后单独做小开口变化和 STOP。|左右指独立位置、实际开口、变化率、限位与间隙证据。|
|F 异常|先无运动注入迟到、冻结或丢失反馈。经过评审后再决定是否开展受限动态故障试次。|看门狗触发、撤销、停止和锁存各自回执，显式恢复验收。|

任一间隙、限位、反馈时效或时钟异常即结束当前试次。先保存部分记录，再判断是否具备重试条件。状态、轨迹、场景或阈值发生变化时，重新审查许可。

## 记录与计算

每条事件带阶段、试次、序列、模型场景路径散列、证书与时间基准。统一记录命令发出、控制器接收、执行器实际位置参考更新、开始响应、STOP、低于冻结速度阈值及持续判据满足的各时间。分别保存命令时间与观测时间，任何字段缺失标明无效。用同一时钟计算延迟与不确定性。停止后剩余位移同时用有符号差值和止动期间峰值位移，关节用 rad，夹爪用 m。HOLD 漂移用观测窗口内相对首个有效点的最大绝对偏差，同时记录实际开口、跟踪误差、碰撞、限位与故障锁存。保留原始测量与阈值，不把 watchdog 的内部状态改变当作停止成功。

架构和字段保存在 configs/p1_stop_plan.json。本文的所有动态测量仍为空。
""")
    print(f"BLOCKED | {case_count} software tests | {len(counts)} pair classes | no motion")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path, required=True)
    main(parser.parse_args().root.resolve(strict=True))
