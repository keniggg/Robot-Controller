"""Compare the native A wrist optics with historical carton proxy rasters."""
import argparse
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from audit_vt01_r27_camera import REUSE, read, ref, load_lines, write

E02B = "SIM-E02-B_20261118T082354Z_1ba6ab"
E01 = "SIM-E01-01_20261118T043732Z_87707d"


def camera_config(model_path):
    doc = ET.parse(model_path)
    camera = doc.find(".//body[@name='Link6']/camera[@name='unknown_rgbd']")
    if camera is None:
        raise ValueError("Link6 fixed wrist camera missing")
    camera = camera.attrib
    q = list(map(float, camera["quat"].split()))
    pos = list(map(float, camera["pos"].split()))
    w, x, y, z = np.asarray(q, dtype=float) / np.linalg.norm(q)
    optical_axis = [-2*(x*z+w*y), -2*(y*z-w*x), -1+2*(x*x+y*y)]
    g = doc.find(".//geom[@name='target_obb']")
    return {
        "model": ref(model_path), "link": "Link6", "cam": camera,
        "nominal_camera_optical_axis_in_link6": optical_axis,
        "position_in_link6_m": pos, "quaternion_wxyz_in_link6_gl": q,
        "target_box_full_dims_mm": [2000*float(x) for x in g.get("size").split()],
        "textures": [ref(model_path.parent / doc.find("./compiler").get("texturedir", "") / x.attrib["file"])
                     for x in doc.findall(".//texture") if "file" in x.attrib],
    }


def audit_view_contact(release):
    annotations = release / "datasets/SIM_E02_B/annotations/view_contact_01/frames.jsonl"
    detector = release / "results/SIM_E02_B/vision/view_contact_01_frames.jsonl"
    geometry = load_lines(annotations)
    prediction = load_lines(detector)
    occurred = []
    if len(geometry) != len(prediction):
        raise ValueError("Frozen geometry and detector ledgers have different lengths")
    for row, pred in zip(geometry, prediction):
        if row["frame_id"] != pred["frame_id"] or row["step"] != pred["step"]:
            raise ValueError("Frozen detection does not match camera sample")
        if row["step"] not in (0, 3000, 3100, 4961, 5000):
            continue
        occurred.append({
            "frame_id": row["frame_id"], "physics_step": row["step"],
            "source_time_s": row["timestamp_sim"], "phase": row["phase"],
            "geometry_state": row["visibility_state"],
            "visible_pixels": row["visible_area_px"],
            "inside_frame_projected_pixels": row["projected_area_px"],
            "target_fov_share": row["fov_coverage_ratio"],
            "target_fov_truncated": row["fov_truncated"],
            "fov_area_method": row["fov_method"],
            "depth_intrinsics": row["camera_intrinsics"],
            "geometry_visible_depth_fraction": row["valid_depth_ratio"],
            "occluder_pixels": row["occlusion_sources"],
            "predicted_bbox_xywh": pred["predicted_bbox_xywh"],
            "confidence": pred["confidence"],
            "detector_status": pred["detection_status"],
            "detector_scheduled": pred["prediction_scheduled"],
            "raw_rgb": ref(release / row["rgb_path"]),
            "raw_depth": ref(release / row["depth_path"]),
        })
    if len(occurred) != 5:
        raise ValueError("Requested source samples absent")
    return {
        "frame_ledger": ref(annotations), "evaluation_source": ref(detector),
        "five_matched_frames": occurred,
    }


def link(ref, relative_to, label):
    return f"[{label}](<{os.path.relpath(ref['path'], relative_to)}>)"


def generate_report(output, summary, comparison, release):
    path = output / "reports/SIM-E03-B-VT-01_腕部相机可观测性分析.md"
    r27 = summary["sequences"]["REUSE__fixed_close"]
    K = r27["intrinsics"]
    archived_camera = comparison["carton_archived_camera"]
    r27_camera = comparison["r27_camera"]
    examples = comparison["view_contact_01"]["five_matched_frames"]
    first = comparison["r27_first_exposure"]
    base_report_dir = release / "reports"
    result = [
        "# SIM-E03-B-VT-01 腕部相机可观测性分析",
        "",
        "**原生 r27 重复图像的原因已经定位。** 六段原生闭合分支共 246 次腕部曝光，目标盒每次均落在画面底边之外。246 个分割画面的第一可见表面全部是 detected_support_plane。原 RGB JPEG 与原始深度均逐帧精确复算成功。此工况的 RGB-D 背景图像有效，目标像素为 0，目标深度支持记为空。原始 JPEG、深度和几何记录绑定同一物理步。",
        "",
        "## 原 A 模型、腕部相机与光学范围",
        "",
        f"原生 r27、G0—G4 冻结模型共用 SHA256 {r27['model_sha256']}。固定 unknown_rgbd 相机挂载于 Link6。光学坐标依次指向右、下、前，渲染坐标转换为 diag(1,-1,-1)，光轴为渲染相机 −z。图像为 {K['width_px']}×{K['height_px']}，焦距 ({K['fx_px']:.6f}, {K['fy_px']:.6f}) px，主点 ({K['cx_px']:.6f}, {K['cy_px']:.6f}) px，近/远裁剪平面 {K['z_near_m']:.9f} / {K['z_far_m']:.4f} m。原预检彩深投影几何差 p95 为 {r27['archived_projection_check_p95_m']:.3g} m，最大 {r27['archived_projection_check_max_m']:.3g} m。前板与光线在距光心约 {r27['archived_acceptable_near_plate_min_m']*1000:.3f}–{r27['archived_acceptable_near_plate_max_m']*1000:.3f} mm 处相交，原归档将其归为名义透明光学窗，未通过近板分类的交点数为 {r27['archived_unaccepted_near_intersections_n']}。这些结果约束理想仿真渲染。真实 D405 镜头、玻璃折射与手眼标定仍需独立测量。 "
        + link(r27_camera["model"], base_report_dir, "原 r27 模型 XML") + " · " + link(r27["source_projection_check"], base_report_dir, "原彩深投影核验"),
        "",
        f"r27 盒体是均匀材质的 80×40×30 mm diagnostic_target。历史 SIM-E01 与 E02-B 共用同一 SHA256 的模型 XML，采用 78.4×25.71×12.5 mm 的 CARTON_REAL_001 物理代理，叠加侧面色块和实拍顶面纹理。两者均采用 A 机械臂来源以及相同的分辨率和内参声明。两套相机外参在 Link6 中有 {comparison['camera_center_displacement_m']*1000:.4f} mm 的中心差、{comparison['relative_orientation_deg']:.4f}° 的三维相对转角和 {comparison['optical_axis_separation_deg']:.4f}° 的光轴夹角。历史 E02-B 的视觉正例不能直接外推到当前原生 r27 腕部相机。 "
        + link(archived_camera["model"], base_report_dir, "E02-B 代理模型与纹理声明"),
        "",
        "| 腕部相机 | Link6 内位置 (m) | Link6 内姿态四元数 wxyz（渲染坐标） |",
        "|---|---|---|",
    ]
    for label, config in [("原生 r27 CAD 名义相机", r27_camera), ("E02-B 历史代理相机", archived_camera)]:
        position = ", ".join(f"{x:.8f}" for x in config["position_in_link6_m"])
        quaternion = ", ".join(f"{x:.8f}" for x in config["quaternion_wxyz_in_link6_gl"])
        result.append(f"| {label} | [{position}] | [{quaternion}] |")
    result.extend([
        "",
        "## 原 r27 的 40 张相同 JPEG",
        "",
        f"首帧腕部相机世界位置为 {np.round(first['camera_world_xyz_m'], 6).tolist()} m，光轴为 {np.round(first['camera_world_forward'], 6).tolist()}。盒中心在腕部光学坐标约为 [+8.879, +127.976, +45.125] mm，正 y 指向图像下缘。盒八个顶点全部位于底部视锥平面外侧。首帧正深度顶点最靠近画面的投影 v 为 {first['front_vertex_projection_uv_bounds_px'][1][0]:.2f} px，底边为 488.50 px。首帧实存中心深度 {first['raw_depth_center_m']:.9f} m，整组解析射线与原深度中心的最大差 {r27['max_raw_depth_center_support_plane_error_m']:.3g} m。腕部相机中心对首帧最大位移 {r27['max_camera_displacement_from_first_m']*1e6:.3f} µm，最大光轴转动 {r27['max_optical_axis_change_from_first_deg']:.6f}°。原 JPEG 解码最大变化 1 个码值。几何出画和背景稳定解释了重复图像。 "
        + link(first["raw_rgb"], base_report_dir, "原始 r27 首帧 JPEG"),
        "",
        "| 物理源 | 原采样数 | 最大相同 JPEG 簇 | 原生渲染 RGB／原始深度逐帧复算 | 底边出画 | 目标像素 |",
        "|---|---:|---:|---:|---:|---:|",
    ])
    for label, sequence in summary["sequences"].items():
        result.append(
            f"| {label} | {sequence['frames']} | {sequence['largest_identical_rgb_group_n']} | "
            f"{sequence['static_rgb_jpeg_byte_exact_frames']} / {sequence['static_depth_array_exact_frames']} | "
            f"{sequence['target_state_histogram']['outside_frustum']} | {sequence['target_rendered_pixels_total']} |"
        )
    result.extend([
        "",
        f"原 REUSE 固定闭合与 GRIP G0 另存的 {comparison['reuse_grip_g0_identical_rgb_and_depth_pairs']} 组采样步和 RGB、深度字节散列逐帧相同，归属同一历史检查点源组。",
        "",
        "## 尺度、裁切、漏检与深度证据",
        "",
        "| SIM-E02-B view_contact_01 实际图像 | 时刻 (s) | YOLO 状态 | 可见／画幅内目标像素 | 可见目标有效深度 | 归因 |",
        "|---|---:|---|---:|---:|---|",
    ])
    outcomes = ["完整投影、检测成功", "存在视场裁切，仍有有效检测",
                "裁切中仍有可见目标，实际调度漏检",
                "首次接触，12 px 属于支持面遮挡，0 px 来自夹指或机械臂",
                "接触中实际调度漏检，目标仍可见"]
    for row, outcome in zip(examples, outcomes):
        result.append(
            f"| {link(row['raw_rgb'], base_report_dir, str(row['frame_id']))} | "
            f"{row['source_time_s']:.3f} | {row['detector_status']} | "
            f"{row['visible_pixels']} / {row['inside_frame_projected_pixels']} | "
            f"{row['geometry_visible_depth_fraction']:.0%} | {outcome} |"
        )
    result.extend([
        "",
        "6.200 秒目标约 63.5% 的完整投影落在成像画幅内，检测器实际漏检。9.922 秒的 8058/8070 仅描述画幅内可见比例，画幅外完整投影面积未能可靠核定。两种比例具有不同分母。接触帧未调度 YOLO。10.000 秒实际调度仍然漏检。有效预测的末次曝光在 6.000 秒，至接触相差 3.922 秒。E02-B 四个视觉正例组使用原归档的黑色哑光支持面渲染配置，保留目标纹理、腕部安装关系和来源物理状态。归档中完全几何遮挡帧数为 0，仅适用于现有构型。",
        "",
        "RGB 与米制深度来自同一相机和同一档状态，保留同分辨率栅格。r27 的背景深度有效，目标深度无定义。历史 E02-B 的可见目标深度可以离线验证。缺失模板和延迟按各自派生来源解释。图像可用、目标在视场内、实体遮挡、检测调度和检测命中分别保存。",
        "",
        "Windows 原生显示与远程渲染接口可以消费原平台状态。腕部记录使用固定 unknown_rgbd，自由相机提供场景上下文。本轮在 Ubuntu 用历史快照复算原彩深图，复算数据属于离线仿真监督。模型、光心、原 CAD、关节轨迹和历史图像数据沿用冻结记录。静态复算中执行的积分步为 0。",
        "",
        "[逐帧几何与深度核验](../datasets/supervision/r27_wrist_camera_geometry.jsonl) · [分试次摘要](../results/r27_wrist_camera_summary.json) · [两套腕部相机差异与历史帧索引](../results/wrist_camera_comparison.json) · [静态核查脚本](../scripts/audit_vt01_r27_camera.py) · [相机比较与报告重建脚本](../scripts/compare_wrist_camera_geometry.py)",
        "",
    ])
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as handle:
        handle.write("\n".join(result))


def run(versions, output, published_release):
    archive = versions / E02B
    original = versions / REUSE / "native_runs/fixed_close/physics/scene/model.xml"
    proxy = archive / "models/SIM_E02_B/carton_proxy/model.xml"
    original_optics = camera_config(original)
    historical_optics = camera_config(proxy)
    e01_xml = ref(versions / E01 / "models/SIM_E01/carton_nominal/model.xml")
    if e01_xml["sha256"] != historical_optics["model"]["sha256"]:
        raise ValueError("Proxy model identities differ across prior E01 and E02-B archives")
    q1, q2 = [np.asarray(c["quaternion_wxyz_in_link6_gl"]) for c in (original_optics, historical_optics)]
    angle = math.degrees(2*math.acos(min(1., abs(q1@q2) / np.linalg.norm(q1) / np.linalg.norm(q2))))
    a1, a2 = [np.asarray(c["nominal_camera_optical_axis_in_link6"]) for c in (original_optics, historical_optics)]
    axis_angle = np.degrees(np.arctan2(np.linalg.norm(np.cross(a1, a2)), a1@a2))
    delta = np.array(original_optics["position_in_link6_m"]) - historical_optics["position_in_link6_m"]
    source_summary = read(output / "results/r27_wrist_camera_summary.json")
    rows = load_lines(output / "datasets/supervision/r27_wrist_camera_geometry.jsonl")
    native_frames = [r for r in rows if r["source_id"] == "REUSE__fixed_close"]
    g0_frames = [r for r in rows if r["source_id"] == "GRIP__G0"]
    if len({(r["source_id"], r["frame_id"]) for r in rows}) != 246:
        raise ValueError("Archive geometry lacks one row per exposure")
    first = native_frames[0]
    pair_count = sum(
        native["physics_step"] == grip["physics_step"]
        and all(native[name]["sha256"] == grip[name]["sha256"] for name in ("raw_rgb", "raw_depth"))
        for native, grip in zip(native_frames, g0_frames)
    )
    metrics = {
        "schema": 1, "r27_camera": original_optics, "carton_archived_camera": historical_optics,
        "e01_same_carton_model_xml": e01_xml,
        "same_xml_declared_intrinsics": all(original_optics["cam"][key] == historical_optics["cam"][key]
                                           for key in ("resolution","sensorsize","focal","principal")),
        "camera_center_displacement_m": float(np.linalg.norm(delta)),
        "relative_orientation_deg": angle, "optical_axis_separation_deg": float(axis_angle),
        "r27_first_exposure": first,
        "reuse_grip_g0_identical_rgb_and_depth_pairs": pair_count,
        "view_contact_01": audit_view_contact(archive),
        "archived_e02b_background_render_policy": ref(archive / "configs/p2_formal_appearance.json"),
        "optics_scope": "virtual camera model among separate historical cohorts; no real calibration inferred",
    }
    write(output / "results/wrist_camera_comparison.json", metrics)
    generate_report(output, source_summary, metrics, published_release)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("versions", "output", "published-release"):
        parser.add_argument("--"+key, type=Path, required=True)
    opts = parser.parse_args()
    run(opts.versions.resolve(strict=True), opts.output.resolve(strict=True),
        opts.published_release.resolve(strict=True))
