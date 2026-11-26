#!/usr/bin/env python3
"""Archive frozen geometry queries and reconstructable collision fixtures."""

import argparse
from collections import Counter
import hashlib
import importlib.util
import json
from pathlib import Path
import subprocess
import sys

import numpy as np


IFACE_NAME = "SIM-E04-B-IFACE_20261118T154446Z_1fdf3f"


def write_once(path, contents):
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists():
        raise FileExistsError(path)
    path.write_text(contents, encoding="utf-8")


def json_contents(data):
    return json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + "\n"


def file_hash(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def query_local(command):
    try:
        result = subprocess.run(command, capture_output=True, text=True, check=False, timeout=5)
    except (FileNotFoundError, subprocess.TimeoutExpired) as error:
        return {"exit_code": None, "error": type(error).__name__}
    return {"exit_code": result.returncode, "output": result.stdout.strip(), "error": result.stderr.strip()}


def environment_info():
    return {
        "packages": query_local(["dpkg-query", "-W", "libfcl0.5", "libfcl-dev", "ros-noetic-fcl",
                                 "libccd2", "libbullet2.88", "libhpp-fcl-dev"]),
        "default_pkg_config_fcl": query_local(["pkg-config", "--modversion", "fcl"]),
        "python_module_available": {
            name: importlib.util.find_spec(name) is not None for name in ("fcl", "hppfcl", "coal", "pybullet")
        },
        "usage": "Existing C++ FCL used only in independent rigid-translation software fixture",
        "package_changes": False,
    }


def snapshots(checker, archived_rows):
    output = []
    for row in archived_rows:
        state = row["state"]
        gaps = checker.pointwise(state["joint_position"])
        if not gaps or not all(gaps):
            raise RuntimeError("Static model geometry observation incomplete")
        pairs = [
            {"pair": p.name, "projection_clearance_lower_m": g.clearance_lower_m,
             "native_penetration_m": g.penetration_m, "native_evidence": g.evidence}
            for p, g in zip(checker.sweeps, gaps)
        ]
        for item in pairs:
            item["supports_separation_m"] = max(0., item["projection_clearance_lower_m"])
        grouped = Counter(item["pair"].split(":")[0] for item in pairs if item["native_penetration_m"] > 1e-7)
        output.append({"trial_id": row["trial_id"], "frame_id": row["frame_id"], "source_group_id": row["source_group_id"],
                       "time_s": state["sim_time"], "joint_position": state["joint_position"],
                       "native_overlap_counts": dict(grouped), "pair_observations": pairs})
    return output


def displacement_evidence(robot, checker, a, b):
    from safety.kinematics_checker import joint_vector

    initial = joint_vector(a)
    ending = joint_vector(b)
    difference = np.abs(ending - initial)
    start = checker._world_shapes(robot.new_static_data(initial))
    final = checker._world_shapes(robot.new_static_data(ending))
    result = []
    for i, s in checker.geometries.items():
        if s.kind == "plane":
            continue
        maximum_vertex_motion = float(np.linalg.norm(final[i][2] - start[i][2], axis=1).max())
        conservative_bound = float(s.motion_weights @ difference)
        result.append({"geom": s.name, "max_observed_vertex_endpoint_motion_m": maximum_vertex_motion,
                       "geometric_bound_m": conservative_bound,
                       "observations_consistent_with_bound": maximum_vertex_motion <= conservative_bound + 1e-7})
    return result


def report(audit, fixtures):
    coverage = audit["coverage"]
    actual = audit["archived_candidate_check"]
    env = audit["local_environment"]
    first = audit["archived_static_snapshots"][0]
    motion = audit["articulated_displacement_sanity_check"]
    middle = fixtures["cases"]["middle_penetration"]
    offcenter = fixtures["cases"]["offcenter_penetration"]
    near = fixtures["cases"]["near_graze"]
    fcl = audit["fcl_rigid_translation_probe"]
    witness = actual.get("witness") or {}
    rows = [
        "# SIM-E04-B-P0 连续碰撞检查报告",
        "",
        "已实现限定模型场景的保守连续检查，完整运动许可保持 **BLOCKED**。冻结模型的起点出现凸包穿透诊断，环境覆盖与代理不确定性仍有缺项。",
        "",
        "## 依赖与核查范围",
        "",
        f"- Ubuntu 已安装 FCL 0.5.0 与 ROS 分发版 0.6.1 的 C++ 库，同时检测到 libccd 与 Bullet。当前默认 pkg-config 报告版本 {env['default_pkg_config_fcl']['output']}。Python 绑定和 hpp-fcl 库的探测记录保存在结果 JSON。未安装、升级或替换依赖。",
        f"- FCL 刚体平移软件夹具记录 {fcl.get('collision')}，首次接触归一化时刻 {fcl.get('reported_first_contact')}，解析值 {fcl.get('expected_first_contact')}。该依赖的双刚体端点插值与整条关节插值经 FK 得到的链路运动存在区别。实际算法逐关节约束每个几何体的最大位移。[FCL 官方说明](https://github.com/flexible-collision-library/fcl#fcl----the-flexible-collision-library)",
        f"- 编译模型使用 {len(coverage['geometry'])} 个碰撞几何体和 {sum(coverage['pair_counts'].values())} 个候选对。包括机器人自碰 {coverage['pair_counts']['robot_self']} 对、机械臂与桌面代理 {coverage['pair_counts']['arm_tabletop_plane']} 对、夹指与桌面代理 {coverage['pair_counts']['finger_tabletop_plane']} 对、夹指与 carton OBB {coverage['pair_counts']['finger_target_proxy']} 对、其余机器人部件与 OBB {coverage['pair_counts']['arm_target_proxy']} 对。",
        "- 等位刚体内部的两片网格重合无需作为两运动体对检查。所有相邻刚体对都保留在诊断清单中。模型本身的 world–Link1 显式排除及父子过滤原样核对，独立诊断未沿用这些过滤规则放行。",
        "- 桌面采用固定无限平面代理。桌沿、桌腿、台架周边与安装接口缺少对应几何。模型内 carton OBB 使用明确的 scenario_config_target 初始姿态，固定用于离线查询。视觉定位误差、贴电子皮肤后几何、实际轨迹偏差尚无独立边界。",
        "",
        "## 方法与漏检边界",
        "",
        "静态查询用 MuJoCo 3.2.3 计算公开机器人关节位姿。网格–网格或网格–长方体分别对所有编译顶点做投影。任一单位轴的分离间隔都是对应凸包欧氏间隙的下界。MuJoCo 静态距离查询提供候选轴和穿透诊断。对平面，直接计算有限凸几何所有顶点沿平面法向的最小有符号距离。",
        "",
        "候选轨迹由关节坐标的分段线性插值定义。每个碰撞几何点到祖先转轴的最大半径由下游偏置、关节行程与几何局部包围半径按三角不等式求界。单个转动关节的位移上界为 R·|Δq|，单个滑动关节为 |Δq|。两个形体各自界的总和限制相对最大位移。对子区间从中点到任意位置，每关节变化量不超过两端差的一半。因此整段间隙下界等于中点分离下界减去两形体位移上界及数值余量。严格大于假设余量的子区间才能通过。程序保留每个通过子区间的上界与限制对。",
        "",
        "端点与中点查询能够报告已发现的穿透。余量不足时继续二分，直到证实整段或者上报穿透、未证实、超时或数据缺失。连续结论来自区间界。密集曲线仅用于软件夹具图示，对比用的实际端点位移检查同样只作数值健全性验证。理想实数条件下，只要每一对的几何和位移上界覆盖正确，满足下界余量的区间内部无法发生遗漏碰撞。当前数值实现使用 0.1 μm 工程误差预算和 1 mm 预验收假设余量，两者均未经外部测量与形式验证，也不覆盖场景缺件、动态跟踪、摩擦接触形变、错配目标、独立安全设备或其他插值。",
        "",
        "## 实际静态模型与软件夹具结果",
        "",
        f"- 已对 {len(audit['archived_static_snapshots'])} 份封存公开姿态查询全部 64 对。首帧静态查询出现 {sum(first['native_overlap_counts'].values())} 对原生穿透报告，包括关节安装处的相邻凸包。筛查候选以封存的首两条公开姿态为端点，结果为 {actual['status']} / {actual['reason']}，首个见证 {witness.get('pair')}，穿透诊断 {1000 * witness.get('penetration_m', 0):.3f} mm。此值是仿真模型的静态凸包诊断。",
        f"- 归档端点位移核对此例涵盖 {len(motion)} 个有限几何体，其中 {sum(x['observations_consistent_with_bound'] for x in motion)} 个的对应顶点位移符合计算界。此例的完整扫掠许可仍无法给出。",
        f"- 软件夹具 middle_penetration 两端正间隙为 {middle['endpoint_signed_clearance_m']} m，中点 t={middle['result']['witness']['time_s']:.2f} s 出现解析穿透。offcenter_penetration 的 t={offcenter['result']['witness']['time_s']:.2f} s 见证依靠自适应细分发现，初始端点和中点均无碰撞。",
        f"- near_graze 的最小解析间隙为 {1000 * min(x['signed_clearance_m'] for x in near['dense_reference']):.2f} mm，低于 1 mm 假设余量，输出 {near['result']['status']}。无碰撞路径、起终点碰撞、自碰、超时、数据缺失和输入不匹配均有独立测试。软件夹具不计入 MuJoCo 物理试次。",
        "",
        "当前缺少完整固定环境几何、可独立核实的碰撞排除表以及面向未来目标定位和动态轨迹的误差界。复核前拒绝签发运动许可。",
        "",
        "[模型和碰撞数值审计](../collision/frozen_scene_audit.json) · [软件夹具数组](../collision/software_fixture_traces.json) · [场景配置](../configs/collision_scene.json)",
    ]
    return "\n".join(rows) + "\n"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--iface-root", type=Path)
    parser.add_argument("--model-root", type=Path)
    args = parser.parse_args()
    root = args.root.resolve()
    iface = args.iface_root or root.parent / IFACE_NAME
    vendor = iface.parent.parent / "project/vendor/mujoco-3.2.3"
    sys.path[:0] = [str(root), str(vendor)]
    from safety.collision_checker import FrozenCollisionChecker
    from safety.collision_checker.fixtures import fixture_cases, fixture_result
    from safety.kinematics_checker import FrozenRobot

    scene_path = root / "configs/collision_scene.json"
    config = json.loads(scene_path.read_text())
    robot = FrozenRobot(args.model_root or root / "models/carton_proxy", config["model_package_hash"])
    checker = FrozenCollisionChecker(robot, config)
    if checker.configuration_error:
        raise RuntimeError(checker.configuration_error)
    archived_path = iface / "results/mujoco_static_public_states.jsonl"
    rows = [json.loads(line) for line in archived_path.read_text().splitlines()]
    one_trial = [row for row in rows if row["trial_id"] == rows[0]["trial_id"]]
    archives = [one_trial[i] for i in (0, 1, len(one_trial) // 2, len(one_trial) - 1)]
    first, second = [row["state"] for row in archives[:2]]
    path = [{"time_s": st["sim_time"] - first["sim_time"], "joint_position": st["joint_position"]}
            for st in (first, second)]
    fcl_receipt = root / "collision/fcl_translation_probe.json"
    static_snapshots = snapshots(checker, archives)
    motion_evidence = displacement_evidence(robot, checker, first["joint_position"], second["joint_position"])
    actual = checker.evaluate(first, path)
    fixtures = {"data_kind": "software_fixture", "cases": {
        name: fixture_result(name, include_dense_reference=True) for name in fixture_cases()
    }}
    audit = {
        "status": "BLOCKED",
        "model_package_hash": robot.model_hash,
        "scene_hash": checker.scene_hash,
        "scene_config_file_sha256": file_hash(scene_path),
        "local_environment": environment_info(),
        "fcl_rigid_translation_probe": json.loads(fcl_receipt.read_text()) if fcl_receipt.is_file() else {"status": "not_run"},
        "coverage": checker.coverage_inventory(),
        "archived_state_source": str(archived_path), "archived_state_sha256": file_hash(archived_path),
        "archived_static_snapshots": static_snapshots,
        "archived_candidate": {"source": "first_two_unmodified_joint_samples_of_first_archived_trial",
                               "interpolation": config["candidate_interpolation"], "path": path},
        "articulated_displacement_sanity_check": motion_evidence,
        "archived_candidate_check": actual,
        "static_native_kinematic_calls": robot.static_kinematics_calls,
        "static_native_state_protection_check_count": robot.unchanged_state_checks,
        "motion_permission_granted": False,
    }
    write_once(root / "collision/frozen_scene_audit.json", json_contents(audit))
    write_once(root / "collision/software_fixture_traces.json", json_contents(fixtures))
    write_once(root / "reports/SIM-E04-B-P0_连续碰撞检查报告.md", report(audit, fixtures))
    print("Collision coverage 64 pairs, frozen model remains BLOCKED.")


if __name__ == "__main__":
    main()
