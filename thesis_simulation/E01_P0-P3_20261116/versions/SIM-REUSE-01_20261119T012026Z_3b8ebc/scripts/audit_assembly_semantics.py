"""Reproduce fixed-base collision semantics on frozen A and P0 models."""
import argparse
import csv
from hashlib import sha256
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

PROJECT = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116")
HISTORY = Path("/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance")
WORKTREE = Path("/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade")
SRDF_PATH = "src/real-arm/alicia_d_moveit/config/alicia_d_descriptions.srdf"
URDF_PATH = ".runtime/candidate_models/expanded_metric_20260929/alicia_expanded_metric_candidate.urdf"
IFACE = PROJECT / "versions/SIM-E04-B-IFACE_20261118T154446Z_1fdf3f"
P0 = PROJECT / "versions/SIM-E04-B-P0_20261118T161259Z_f571fb"
E02B = PROJECT / "versions/SIM-E02-B_20261118T082354Z_1ba6ab"
STABILITY = HISTORY / "simulation_A_stability_20261105T081600Z/comparison_r1/mimic_adjacent_implicit"
SUPPLEMENT = HISTORY / "simulation_supplement_completion_20261109T041430Z"
SOURCE_MODELS = {
    "A_imported_static": HISTORY / "simulation_automation_20261104_r1/static_A_display_r1/capture/scene/model.xml",
    "A_qualified_component": STABILITY / "scene/model.xml",
    "task1583_source1562": SUPPLEMENT / "link_r1581/experiments/clock_full_r1583/physics/scene/model.xml",
    "task1599_source1592": SUPPLEMENT / "link_r1597/experiments/support_diagnostic_full_r1599/physics/scene/model.xml",
    "SIM-E02-B_carton": E02B / "models/SIM_E02_B/carton_proxy/model.xml",
    "SIM-E04-B-IFACE": IFACE / "models/carton_proxy/model.xml",
    "SIM-E04-B-P0": P0 / "models/carton_proxy/model.xml",
}
RUNTIME_DOC = "https://mujoco.readthedocs.io/en/3.2.3/computation/index.html#selection"


def ref(path):
    return {"path": str(path), "sha256": sha256(path.read_bytes()).hexdigest()}


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def write_json(output, value):
    with output.open("x", encoding="utf-8") as stream:
        json.dump(value, stream, ensure_ascii=False, allow_nan=False, indent=2)
        stream.write("\n")


def assert_equal(a, b, message):
    if a != b:
        raise RuntimeError(message)


def geom_label(mj, model, index):
    obj = mj.mjtObj
    explicit = mj.mj_id2name(model, obj.mjOBJ_GEOM, index)
    if explicit is not None:
        return explicit
    if model.geom_type[index] == int(mj.mjtGeom.mjGEOM_MESH):
        return mj.mj_id2name(model, obj.mjOBJ_MESH, int(model.geom_dataid[index]))
    return "geom_" + str(index)


def observe_native(mj, np, model, q):
    """One fixed-pose native collision pass with the original engine filters."""
    data = mj.MjData(model)
    for name, pos in q.items():
        jid = mj.mj_name2id(model, mj.mjtObj.mjOBJ_JOINT, name)
        if jid < 0:
            raise ValueError("Original A joint was not found: " + name)
        data.qpos[model.jnt_qposadr[jid]] = pos
    protected = (data.ctrl.copy(), data.qpos.copy(), data.qvel.copy(), data.time)
    mj.mj_fwdPosition(model, data)
    assert np.array_equal(data.ctrl, protected[0]) and np.array_equal(data.qpos, protected[1])
    assert np.array_equal(data.qvel, protected[2]) and data.time == protected[3]
    contacts = [{"geometries": [geom_label(mj, model, int(i)) for i in c.geom],
                 "distance_m": float(c.dist)} for c in data.contact]
    return {
        "contact_count": int(data.ncon),
        "fixed_base_assembly_contacts": sum(set(it["geometries"]) == {"base_link", "Link1"}
                                            for it in contacts),
        "contacts": contacts,
        "state_and_control_unchanged": True,
    }


def audit_models(mj, np, shell_declaration, q):
    rows = {}
    for stage, path in SOURCE_MODELS.items():
        xml = path.read_bytes()
        structure = shell_declaration(xml)
        meshdir = ET.fromstring(xml).find("compiler").get("meshdir", ".")
        model = mj.MjModel.from_xml_path(str(path))
        required_assets = {n: ref(path.parent / meshdir / (n + ".STL")) for n in ("base_link", "Link1")}
        row = {
            "model": ref(path), "structure": structure, "assembly_meshes": required_assets,
            "nq": model.nq, "nv": model.nv, "nu": model.nu,
            "compiled_exclusion_signatures": model.exclude_signature.tolist(),
            "compiled_parent_filter_enabled": not bool(model.opt.disableflags & int(mj.mjtDisableBit.mjDSBL_FILTERPARENT)),
            "native_first_public_pose": observe_native(mj, np, model, q),
        }
        scene_manifest = path.parent / "manifest.json"
        if scene_manifest.is_file():
            m = load(scene_manifest)
            assert_equal(m["model_sha256"], row["model"]["sha256"], "Historical manifest model mismatch: " + stage)
            row["native_run_id"] = m["run_id"]
            row["manifest"] = ref(scene_manifest)
        if (path.parent.parent / "model_audit.json").is_file():
            audit = path.parent.parent / "model_audit.json"
            content = load(audit)
            row["archived_model_audit"] = ref(audit)
            row["historical_srdf_sha256"] = content["semantic_corrections"]["sources"]["adjacency_srdf"]["sha256"]
            assert_equal(row["compiled_exclusion_signatures"], content["collision_exclusion_signatures"],
                         "Native compiled signature mismatch: " + stage)
        rows[stage] = row
    for stage, row in rows.items():
        common = rows["A_imported_static"]
        for name in ("base_link", "Link1"):
            assert_equal(row["assembly_meshes"][name]["sha256"], common["assembly_meshes"][name]["sha256"],
                         "Base assembly geometry source differs: " + stage)
        assert_equal(row["structure"]["world_collision_meshes"], ["base_link"], "Unexpected world collision scope")
        assert_equal(row["compiled_exclusion_signatures"], [] if stage == "A_imported_static" else [1],
                     "Native explicit rule differs unexpectedly")
    assert_equal(rows["task1583_source1562"]["model"]["sha256"], rows["task1599_source1592"]["model"]["sha256"],
                 "Historical task models differ")
    thesis = [rows[k]["model"]["sha256"] for k in ("SIM-E02-B_carton", "SIM-E04-B-IFACE", "SIM-E04-B-P0")]
    assert_equal(len(set(thesis)), 1, "E02-B, IFACE and P0 model identities differ")
    return rows


def audit_pairs(original, aligned, original_report, srdf):
    srdf_rules = {
        frozenset((x.get("link1"), x.get("link2"))): x.get("reason")
        for x in ET.fromstring(srdf).findall("disable_collisions")
    }
    m = original.model
    inventories = [dict((x["pair"], x) for x in row["pair_observations"])
                   for row in original_report["archived_static_snapshots"]]
    aligned_set = set(name for name, _, _ in aligned.pairs)
    results = []
    for name, first, second in original.pairs:
        a, b = [int(m.geom_bodyid[i]) for i in (first, second)]
        shape_a, shape_b = original.geometries[first], original.geometries[second]
        srdf_rule = srdf_rules.get(frozenset((shape_a.name, shape_b.name)), "")
        parent_filtered = (a != 0 and b != 0
                           and (int(m.body_parentid[a]) == b or int(m.body_parentid[b]) == a))
        considered = name in aligned_set
        results.append({
            "category": name.split(":", maxsplit=1)[0], "geometry_pair": name,
            "geom_1_id": first, "geom_2_id": second, "rigid_body_1": shape_a.body, "rigid_body_2": shape_b.body,
            "srdf_link_rule": srdf_rule,
            "original_native_filter": ("explicit_A_world_Link1" if not considered else
                                       ("implicit_non_world_parent" if parent_filtered else "active_candidate")),
            "independent_check": "retained_for_clearance_and_veto" if considered else "diagnostic_only_reviewed_assembly",
            "p0_start_overlap_mm": inventories[0][name]["native_penetration_m"] * 1000,
            "p0_max_overlap_across_four_poses_mm": max(rows[name]["native_penetration_m"] for rows in inventories) * 1000,
        })
    assert_equal(len(results), 64, "P0 audited pair table is incomplete")
    assert_equal(sum(x["independent_check"].startswith("retained") for x in results), 63, "Pair removal exceeded scope")
    assert_equal(sum(x["original_native_filter"] == "implicit_non_world_parent" for x in results), 10,
                 "Unexpected native implicit topology")
    return results


def main(args):
    root = args.output.resolve()
    sys.path[:0] = [str(root), str(P0), str(PROJECT / "project/vendor/mujoco-3.2.3"), str(args.worktree)]
    from safety.assembly_semantics import EXPECTED_BUNDLE, PAIR, aligned_copy, declaration
    from safety.collision_checker import FrozenCollisionChecker
    from safety.kinematics_checker import FrozenRobot
    from simulation_validation import a_model_semantics
    import mujoco as mj
    import numpy as np

    if mj.__version__ != "3.2.3":
        raise RuntimeError("Unexpected MuJoCo version")
    callbacks = [mj.get_mjcb_control(), mj.get_mjcb_contactfilter()]
    assert_equal(callbacks, [None, None], "Unexpected callbacks")
    srdf = args.worktree / SRDF_PATH
    urdf = args.worktree / URDF_PATH
    path_urdf = urdf if urdf.is_file() else WORKTREE / URDF_PATH
    srdf_bytes = srdf.read_bytes()
    geometry = P0 / "models/carton_proxy/model.xml"
    original = FrozenCollisionChecker(
        FrozenRobot(geometry.parent, EXPECTED_BUNDLE), load(P0 / "configs/collision_scene.json")
    )
    aligned, proof = aligned_copy(original, geometry.read_bytes(), srdf_bytes, a_model_semantics.restore_semantics)

    scenario_source = P0 / "kinematics/scenario_request.json"
    scenario = load(scenario_source)
    q = scenario["public_state"]["joint_position"]
    model_rows = audit_models(mj, np, declaration, q)
    before = original.evaluate(scenario["public_state"], scenario["path"])
    after = aligned.evaluate(scenario["public_state"], scenario["path"])
    assert before["status"] == "COLLISION" and before["witness"]["pair"] == PAIR
    assert after["status"] == "COLLISION" and after["witness"]["pair"] != PAIR
    assert before["motion_permission_granted"] is after["motion_permission_granted"] is False

    original_report = load(P0 / "collision/frozen_scene_audit.json")
    pair_rows = audit_pairs(original, aligned, original_report, srdf_bytes)
    actual_overlap = after["witness"]["penetration_m"] * 1000
    historical_trial = STABILITY / "round_00/results.json"
    earlier = load(historical_trial)
    joint = ET.parse(path_urdf).find("joint[@name='Joint1']")
    joint_data = {x: dict(joint.find(x).attrib) for x in ("origin", "parent", "child", "axis")}
    joint_data["type"] = joint.get("type")
    audit = {
        "status": "BLOCKED_FOR_NEW_RESEARCH_AUTHORITY",
        "scope": "original A assembly semantics and independent P0 diagnostic alignment",
        "mujoco_version": mj.__version__, "mj_step_calls": 0, "control_writes": 0, "hardware_calls": 0,
        "static_native_position_calls": len(model_rows),
        "static_independent_kinematics_calls": original.robot.static_kinematics_calls,
        "target_or_environment_truth_fed_to_algorithm": False,
        "original_srdf": ref(srdf), "original_a_semantics_code": ref(Path(a_model_semantics.__file__)),
        "reference_urdf": ref(path_urdf), "joint1_urdf": joint_data,
        "source_proof": proof, "models": model_rows, "before_alignment": before, "after_alignment": after,
        "test_pose_and_path": ref(scenario_source), "p0_snapshot_diagnostics": ref(P0 / "collision/frozen_scene_audit.json"),
        "qualified_component_receipt": ref(historical_trial), "qualified_component_result": {
            name: earlier[name] for name in ("success", "stability_qualified", "termination", "hardware_connected")
        },
        "diagnostic_pairs_total": len(pair_rows), "aligned_guard_pairs": len(aligned.pairs),
        "same_rigid_body_pairs_excluded_before_64": original.structural_pairs,
        "independent_retained_native_parent_filter_count": sum(x["original_native_filter"] == "implicit_non_world_parent"
                                                               for x in pair_rows),
        "motion_permission_granted": False, "full_scene_coverage": False,
        "mujoco_primary_reference": RUNTIME_DOC,
    }
    write_json(root / "audit/assembly_semantics.json", audit)
    with (root / "audit/collision_pair_dispositions.csv").open("x", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(pair_rows[0]))
        writer.writeheader()
        writer.writerows(pair_rows)
    write_report(root, audit, actual_overlap)


def write_report(root, audit, actual_overlap):
    rows = []
    for label, item in audit["models"].items():
        note = ("无" if not item["compiled_exclusion_signatures"] else "`world/Link1`")
        rows.append(f"|{label}|`{item['model']['sha256'][:12]}`|{note}|"
                    f"{item['native_first_public_pose']['fixed_base_assembly_contacts']}|")
    table = "\n".join(rows)
    pair_n = audit["independent_retained_native_parent_filter_count"]
    before_mm = audit["before_alignment"]["witness"]["penetration_m"] * 1000
    after_pair = audit["after_alignment"]["witness"]["pair"]
    body = f"""# SIM-REUSE-01 碰撞检查与历史模型语义核验

**P0 的 {before_mm:.2f} mm 起点阻断来自原 A 模型已审查的基座装配对。** 本轮离线适配器只把该对改为记录诊断，保留全部 63 个其他对参与独立检查。重放同一冻结路径后，首个剩余见证为 `{after_pair}`，静态凸包重叠约 {actual_overlap:.2f} mm。新策略的独立运动许可仍为 **BLOCKED**。

## 装配排除来源和范围

生产 MoveIt SRDF `alicia_d_descriptions.srdf` 第 44 行将 `Link1/base_link` 标为 `Adjacent`，其完整 SHA-256 与已验收 A 组件和任务 1583、1599 记载一致。A 来源 URDF 的 `Joint1` 在固定底座与 Link1 间绕 Z 轴旋转，关节安装原点为 (0, 0, 0.1295) m。两个装配 STL 在原 A、通过任务、失败任务和论文模型之间逐字节一致。

原 `simulation_validation/a_model_semantics.py` 35–50 行只有在 `world` 的唯一直接活动碰撞几何是 `base_link` 时才恢复该排除。桌面属于独立 `detected_support` 刚体，目标属于 `diagnostic_target`。编译模型中 `world` 和 `Link1` 各仅有一个活动碰撞网格，编号为 1 和 3，唯一的显式排除签名为 `[1]`。适配器调用原 `restore_semantics` 在内存复算此规则，同时核验本次模型包、模型 XML、SRDF、编译层体和网格映射。排除按两件碰撞网格生效，无空间裁剪区域。它有该 A 仿真装配对的来源依据，无法从凸包距离推断真实装配的局部公差。与 MuJoCo 默认父子过滤不同，`world` 为默认父子过滤的例外。 [MuJoCo 3.2.3 碰撞选择](RUNTIME_DOC)

## 模型与静态复验

所有模型使用同一份 P0 封存公开机器人姿态，目标和桌面保持各模型自己的既定初态。每个模型调用一次 MuJoCo 位置阶段查询原生接触，核对时间、关节和 ctrl 前后一致。原生接触列表与独立几何有符号距离分别保存。

|实例|模型 SHA-256 前缀|显式排除|基座–Link1 原生接触数|
|---|---|---|---:|
{table}

原静态 A 是恢复装配语义之前的导入体。已验证的动态 A 组件和任务 1583、1599 都恢复了同一个显式装配排除。1583 与 1599 使用逐字节相同的模型 XML，因此该对的语义不解释 1599 失败。SIM-E02-B carton 的 XML 与 IFACE、P0 逐字节相同。P0 的差异在独立诊断器主动保留了该对。归档的 P0 记录及模型原样保留。

## 逐对处置与可复用边界

原 64 对含 44 个自碰对、10 个机器人与桌面代理对和 10 个机器人与目标代理对。只将已审查的 `base_link~Link1` 从独立间隙和否决计算移到诊断，保留 43 个自碰对、8 个机械臂—桌面、2 个夹指—桌面、8 个机械臂—目标和 2 个夹指—目标。全 64 对的原始重叠和判定在 CSV 中。原模型的隐式非世界父子过滤影响 {pair_n} 对，这些对在独立研究检查中仍然保留。MoveIt SRDF 的其他 `Adjacent` 或 `Never` 记录保留为来源信息，不能自动成为此凸包扫掠检查的豁免。原来不进入 64 对的同刚体那一对在 JSON 另列。

源于安装几何或已有默认过滤的后续见证，仍须在需要扩展独立授权时逐对核证。桌缘、支撑结构、真实轨迹误差和动态停止等证据缺口独立存在。现有 MoveIt/FCL 规划或原 MuJoCo 组件回归可使用各自冻结守卫。本次独立适配器未实施原仿真物理运动，也未接入执行器。新策略继续要求独立、与具体风险相符的验证。

[逐对碰撞处置表](../audit/collision_pair_dispositions.csv) · [数值核验与原始 SHA-256](../audit/assembly_semantics.json) · [只读复验脚本](../scripts/audit_assembly_semantics.py)
""".replace("RUNTIME_DOC", RUNTIME_DOC)
    with (root / "reports/SIM-REUSE-01_碰撞检查与历史模型语义核验.md").open("x", encoding="utf-8") as handle:
        handle.write(body)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", required=True, type=Path)
    p.add_argument("--worktree", type=Path, default=WORKTREE)
    main(p.parse_args())
