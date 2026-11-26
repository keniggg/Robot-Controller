"""Archive clock and servo reasoning for the blocked P0 dynamic verification."""
import argparse
from pathlib import Path
import sys

from study_p0 import IFACE, check_root, load, require, save, sha

DOC = "https://mujoco.readthedocs.io/en/3.2.3/XMLreference.html#actuator-position"
COMPUTATION = "https://mujoco.readthedocs.io/en/3.2.3/computation/index.html"


def analysis(root):
    check_root(root)
    local = root / "results/model_constraint_audit.json"
    m = load(local)
    require(m["status"] == "PASS_frozen_model", "Model audit did not pass")
    prior_file = IFACE / "results/model_actuator_audit.json"
    prior = load(prior_file)
    plan_path = root / "configs/dynamics_policy.json"
    policy = load(plan_path)
    require(prior["timestep_s"] == policy["physics_period_s"], "Unexpected clock")
    request_path = root / "kinematics/scenario_request.json"
    request = load(request_path)
    sys.path.insert(0, str(root))
    from safety.dynamics import evaluate_dynamics
    preflight = evaluate_dynamics(None, request["public_state"], request["path"])
    result = {
        "status": "BLOCKED",
        "evidence_type": "compiled_model_and_archived_sampling_analysis",
        "model_package_hash": prior["bundle_sha256"],
        "servo_law": "p = clip(kp * (u_limited - l) - kv * l_dot, actuator_force_bounds)",
        "formula_scope": "compiled fixed gain and affine bias, unit gear and archived XML control ranges",
        "servo_position_error": "e = u_limited - l; no independent echo in archived public state",
        "joint_equation": "M(q) q_ddot + c(q, q_dot) = tau + J(q)^T f",
        "unavailable_acceleration_factors": ["configuration-dependent effective inertia", "gravity and bias coupling",
                                             "joint and finger equality constraints", "saturation and contacts",
                                             "certified execution tracking envelope"],
        "observed_public_joint_ranges": {j["joint_name"]: j.get("archived_velocity_observed_range")
                                         for j in m["joints"] if j.get("public")},
        "compiled_actuators": m["actuators"],
        "clock_arithmetic": {
            "servo_period_s": prior["timestep_s"], "policy_period_s": policy["decision_period_s"],
            "archive_state_nominal_period_s": 1.0 / policy["archived_public_state_rate_hz"],
            "nominal_steps_per_policy_period": 5, "nominal_policy_ticks_per_archive_period": 100.0 / 15.0,
            "archive_resampling_adds_sensor_observations": False,
        },
        "handoff": policy["future_bridge_schedule_assumption"],
        "stop_model": {
            "local_damping_toy_formula_assumption": "e=0, zero external force, constant effective inertia I: v(t)=v0 exp(-kv*t/I)",
            "model_wide_force_balance_known_during_stop": False,
            "historical_0_01_rad_s_scope": "presettle criterion",
            "bounded_stop_trajectory_verified": False,
            "dynamic_stop_measurement": None,
        },
        "preflight_check": preflight,
        "sources_sha256": {str(prior_file): sha(prior_file),
                           str(local.relative_to(root)): sha(local),
                           str(plan_path.relative_to(root)): sha(plan_path),
                           str(request_path.relative_to(root)): sha(request_path)},
        "references": [DOC, COMPUTATION],
    }
    save(root / "results/dynamics_analysis.json", result)
    report = """# SIM-E04-B-P0 速度与动态约束分析

**动力学验收为 BLOCKED。** 冻结模型给出位置目标范围、关节位置限位和执行器力限。安全关节速度、加速度、夹爪开口速率、闭环跟踪误差和动态停止界均留空。

## 位置伺服

八个伺服为单位传动比的位置执行器。按 MuJoCo 3.2.3 编译配置，标量伺服输出为 \(p=\\operatorname{clip}(k_p(u_\\mathrm{lim}-l)-k_v\\dot l, p_\\mathrm{min},p_\\mathrm{max})\)。\(u_\\mathrm{lim}\) 是限幅后的位置参考，\(l\) 和 \(\\dot l\) 是传动位置和速度。关节位置误差为 \(u_\\mathrm{lim}-l\)。旋转轴力矩限幅为 ±12 N·m，夹指力限幅为 ±5 N。关节加速度还取决于构型相关惯量、重力与偏置、双指等式约束、关节限位和接触力。位置增益及力限幅本身无法约束动态跟踪误差和停止距离。 [MuJoCo 3.2.3 位置伺服](DOC_LINK) · [MuJoCo 运动方程](COMPUTATION_LINK)

历史公开速度按模型复核报告记录。旧 0.01 rad/s 用于预抓取静定判定。历史记录没有独立命令回显，当前分析没有对执行误差或速度峰值作认证。开口变化率为右指滑动速度减左指滑动速度。候选路径的分段速度是关节参考增量除以节点时间差，折点可能有不连续的参考速度。该诊断不支持签发有限加速度界。

## 100 Hz 与 500 Hz 衔接

未来接口采用待验证的零阶保持设计。100 Hz 每 10 ms 提议一次，名义 500 Hz 每 2 ms 更新物理积分，时钟对齐时一段许可参考覆盖五个积分周期。整条参考轨迹、调度方式及误差包络必须一起纳入验证。内部插值会改变轨迹，必须重新验证。任何新参考都须重新绑定当前状态，过期、迟到或重复帧不能刷新许可。原始约 15 Hz 反馈间隔为 66.7 ms，同一历史快照可被多次读取，仍只有一次状态观测。将来须独立记录接收、参考实际生效和状态反馈的时间戳。

## STOP、HOLD 与实验边界

若位置误差瞬时为零，理论上仍有速度阻尼项。将等效惯量视为常量、令外力为零才得到单自由度指数衰减关系，属于明确的 assumption。实际 STOP 的指令接收、执行器目标次序、制动作用、耦合及饱和均会改变停止响应。HOLD 是参考保持，实际漂移须实测。P0 中动态停止时间、停止距离和 HOLD 漂移没有测量值。

数值证据见 results/dynamics_analysis.json。后续 P1 试验仍 HOLD。
""".replace("DOC_LINK", DOC).replace("COMPUTATION_LINK", COMPUTATION)
    with (root / "reports/SIM-E04-B-P0_速度与动态约束分析.md").open("x", encoding="utf-8") as handle:
        handle.write(report)
    print("Dynamics BLOCKED; model analysis saved; no plant response generated")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path, required=True)
    analysis(parser.parse_args().root.resolve(strict=True))
