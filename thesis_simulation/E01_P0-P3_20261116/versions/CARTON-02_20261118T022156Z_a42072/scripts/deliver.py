"""Validate and seal CARTON-02 results without changing historical evidence."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from scope import PRIOR, read_json, repo_state, sha, verify, write_json


def rows(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def relative_hashes(root, paths):
    return {str(p.relative_to(root)): sha(p) for p in sorted(set(paths)) if p.is_file()}


def figure_checks(root, only_validate=False):
    fpath = root/"carton02_figure_manifest.json"
    lineage = root/"carton02_data_lineage.csv"
    primary = read_json(fpath)
    duplicate = read_json(root/"results/figure_rebuild/carton02_figure_manifest.json")
    data = rows(lineage)
    assert primary["count"] == duplicate["count"] == 12
    assert primary["outputs"] == duplicate["outputs"] == 24
    associations = {(x["figure_id"],x["source_path"],x["source_sha256"]) for x in data}
    files, checked = [], {}
    for a,b in zip(primary["figures"],duplicate["figures"]):
        assert a["figure_id"] == b["figure_id"]
        assert a["sources"] == b["sources"]
        assert len(a["outputs"]) == len(b["outputs"]) == 2
        for s in a["sources"]:
            path = s["path"]
            if path not in checked:
                checked[path] = sha(Path(path))
            assert checked[path] == s["sha256"]
            assert (a["figure_id"],path,s["sha256"]) in associations
        for ap,bp in zip(a["outputs"],b["outputs"]):
            left,right = (root/ap["path"]).resolve(),(root/bp["path"]).resolve()
            left.relative_to(root/"figures")
            right.relative_to(root/"results/figure_rebuild")
            assert left.name == right.name
            assert sha(left) == ap["sha256"] == bp["sha256"] == sha(right)
            files.append({"original":ap["path"],"independently_rebuilt":bp["path"],"sha256":ap["sha256"]})
    result = {"pairs":len(files),"byte_identical":len(files), "unique_source_files":len(checked),
              "lineage_rows":len(data), "files":files}
    if not only_validate:
        write_json(root/"results/figure_rebuild_validation.json",result)
    return result


def input_checks(root):
    baseline = read_json(root/"source_snapshot/frozen_inputs.json")
    changed = [p for p,item in baseline["sources"].items() if sha(Path(p)) != item["sha256"]]
    repo = repo_state()
    return dict(frozen_files=baseline["count"], changed=changed,
                production_head_matches=repo["commit"]==baseline["repository"]["commit"],
                production_status_matches=repo["status"]==baseline["repository"]["status"])


def metric_checks(root):
    projection = rows(root/"results/reprojection/residual_vectors.csv")
    defects = []
    for row in projection:
        p = np.array([float(row[f"B_projected_{a}_px"]) for a in ("x","y")])
        q = np.array([float(row[f"B_observed_{a}_px"]) for a in ("x","y")])
        d = np.array([float(row[f"B_residual_d{a}_px"]) for a in ("x","y")])
        assert np.allclose(p-q,d,rtol=0,atol=1e-12)
        assert abs(np.linalg.norm(d)-float(row["B_residual_norm_px"])) < 1e-12
        defects.append(float(np.linalg.norm(d)))
    reference = [16.4760,16.3044,8.5839,11.4060]
    assert np.allclose(defects,reference,rtol=0,atol=.001)
    annotation = rows(root/"annotations/manual_review/index.csv")
    assert len(annotation) == 30
    for row in annotation:
        assert row["annotation_status"] == "pending_review"
        template = read_json(root/row["labelme_template_path"])
        assert not template["shapes"]
        assert (root/row["rgb_path"]).is_file()
    tracked = rows(root/"results/tracking/frame_metrics.csv")
    assert len(tracked) == 30
    for ix, row in enumerate(tracked):
        if row["state"]!="observed":
            for f in ("observed_mask_path","mask_center_x_px","depth_median_m","visible_centroid_x_m"):
                assert not row[f], (ix,f)
    counts = {view: {state: sum(i["view"]==view and i["state"]==state for i in tracked)
        for state in ("observed","coasting","lost","no_detection")} for view in ("A","repeat","B")}
    assert [counts[v]["observed"] for v in ("A","repeat","B")] == [10,9,0]
    assert counts["repeat"]["coasting"] == 1 and counts["B"]["no_detection"] == 10
    stage = read_json(root/"results/failure_cases/b_detector_stage.json")
    b = [row for row in stage["rows"] if row["view"]=="B"]
    assert len(b)==10 and all(row["box_count"]==0 and row["mask_count"]==0 for row in b)
    assert sum(row["prior_anchor_mask_equal"] is True for row in stage["rows"]) == 1
    camera = read_json(root/"results/camera/camera_unit_tests.json")
    assert camera["passed"] == camera["total"]
    for test,n in (("geometry_unit_tests",5),("tracking_unit_tests",9)):
        txt = (root/f"logs/{test}.log").read_text()
        assert f"Ran {n} tests" in txt and txt.rstrip().endswith("OK")
    return {"camera_passed":camera["passed"],"geometry_unit_passed":5,"tracking_unit_passed":9,
            "semantic_provenance_contracts_passed":True,"candidate_templates":30,"states":counts,
            "residual_vectors_verified":defects,"B_no_box_no_instance":len(b),
            "A_anchor_prediction_reproduced":True}


def write_report(path, body):
    with path.open("x", encoding="utf-8") as stream:
        stream.write(body.rstrip()+"\n")


def create_reports(root, checks):
    geometric = read_json(root/"results/cross_view/geometry_summary.json")
    record = read_json(root/"results/reprojection/diagnostics.json")
    matches = read_json(root/"results/cross_view/feature_correspondence.json")
    tracking = read_json(root/"results/tracking/summary.json")["bursts"]
    repeated = read_json(root/"results/cross_view/repeat_comparison.json")
    sse = read_json(root/"results/camera/sdk_sse_alignment_audit.json")
    sensitivity = read_json(root/"results/camera/sdk_alignment_sensitivity.json")
    pairs = sensitivity["paired_cross_view"]
    first_sensitivity = max(pairs[0]["projection_shift_px"])
    max_sensitivity = max(max(pair["projection_shift_px"]) for pair in pairs)
    width_diffs = [abs(x["short_edge_difference_mm"]) for x in sensitivity["rows"] if x["view"]=="B"]
    extra = (f"将这一因素单独改为包含畸变的模式，其他参数固定。首帧四角投影最大变化 "
             f"{first_sensitivity:.3f} px，十个索引配对中最大变化 {max_sensitivity:.3f} px，"
             f"B 短边配对最大变化 {max(width_diffs):.3f} mm。")
    modes = ("A","repeat","B")
    gtables=[]
    for v in modes:
        rect=next(x for x in geometric if x["view"]==v and x["depth_domain"]=="rectified")
        nat=next(x for x in geometric if x["view"]==v and x["depth_domain"]=="native")
        dim=lambda x: f"{x['long_mm_min_median_max'][1]:.2f} × {x['short_mm_min_median_max'][1]:.2f}"
        gtables.append(f"|{v}|{dim(rect)}|{dim(nat)}|{rect['valid_fraction_median']*100:.2f}%|")
    ttable=[]
    for v in modes:
        d=tracking[v]
        n=d["frame_count"]
        if d["detected_count"]:
            m=d["metrics"]
            tooltip=f"{d['mask_center_jitter_px']['radial_deviation']['median']:.2f} px"
            jitter=f"{d['visible_centroid_jitter_mm']['radial_deviation']['median']:.2f} mm"
            values=[f"{m['adjacent_mask_iou']['median']:.3f}",tooltip,
                    f"{100*m['valid_depth_fraction']['median']:.2f}%",jitter]
        else:
            values=["—"]*4
        c=d["states"]["observed"]
        ttable.append(f"|{v}|{d['detected_count']}/{n}|{c}/{n}|{'|'.join(values)}|")
    rlist="、".join(f"{r:.3f}" for r in checks["residual_vectors_verified"])
    repeat=tracking["repeat"]["gap_events"][0]
    print_stats=matches["printed_face"]["holdout"]
    hold=print_stats["recorded_tf_fitted_source_plane"]
    hom=print_stats["homography"]
    base_dy=record["comparison_branches"][0]["median_delta_xy_px"][1]
    disp=record["feature_homography_vs_B_outline_candidates"]["median_delta_xy_px"][1]
    sse_b=max(sse["corner_domain_check"]["B"]["displacement_magnitude_px"])
    repeat_centroid=float(np.linalg.norm(np.array(repeated["A_repeat_filtered_centroid_difference_xyz_mm"])))
    report = f"""# CARTON-02 跨视点几何一致性与静态跟踪验证

**完成离线几何诊断和静态跟踪验证。A 与 repeat 支持约 0.6 秒的短时静态观察。B 可获得局部几何，但冻结 YOLO 在 B 未返回检测。进入动态验证的前置条件暂未满足。**

## 1. B 的重投影误差来源

B 四点从原始 A 深度、固定候选角点与历史 TF 重算，残差依次 **{rlist} px**，与 CARTON-01 静态投影的最大坐标差 {record['original_polygon_max_point_difference_px']:.5f} px。纵向残差中位数为 **+{base_dy:.2f} px**。三组内参一致，原生、对齐及矫正数据链逐帧审计，图像域漏转换与 TF 乘法方向错误在已保存输入的计算中均未发现。用错误的原始画布 K 会人为让部分残差变小，专项分析保留了这一反例。

历史原生 Z16 → aligned 逐像素复现 {sse['exact_frames']}/30，符合 SDK 2.56.5 的 SSE 对齐路径。该分支投影到原生彩色画布时省略历史彩色逆 Brown 畸变项。B 四角附近两种投影公式的最大连续位移 {sse_b:.2f} px。{extra} 原生和已处理深度替代源平面时，投影相对基线最多改动约 1.00 和 1.34 px。源 ROI 从不腐蚀到腐蚀 16 px 时，最大改动 3.80 px。真实 RGB-D 边缘物理误差仍待独立标靶测量。

**直接证据指向跨视点选到的可见边界或角点不一致，尤其影响纵向分量。** 用包装面内 SIFT 印刷特征留出 {hold['n']} 对，历史 TF 与 A 平面直接投影的误差中位数为 **{hold['norm_min_median_max_px'][1]:.2f} px**，纵向中位数仅 +{hold['median_delta_xy_px'][1]:.2f} px。同视图对的二维单应性在这些留出点上中位数 **{hom['norm_min_median_max_px'][1]:.2f} px**。它从 A 外推到 B 轮廓后，与 B 手选候选点之间仍出现 +{disp:.2f} px 的纵向中位差。候选特征匹配曾用历史几何宽门限筛除粗错配，留出只针对单应性拟合。桌垫参照匹配不足以提供独立世界坐标。剩余误差无法在手眼、跨段物体微动、深度偏差及包装非平整之间唯一分解。没有优化手眼或覆盖旧标注。

## 2. 真实尺度和 A/repeat 的短时稳定性

|视点|矫正深度长×短 mm|原生反投影长×短 mm|候选顶面支持域有效比例中位数|
|---|---:|---:|---:|
{chr(10).join(gtables)}

约 78.4 mm 的可见长边在 A 与 B 复现。repeat 的候选四角由人工在本次独立点选并参考 A 的角序，长边 77.69 mm。三段是一个场景内的三次静态观察。短边 A/repeat 接近，B 约多 2.9 mm。用包装印刷对应把 A 的轮廓定义外推到 B 并与实采 B 平面求交，B 首帧短边从 **28.12 mm 改为 25.71 mm**。这说明边界定义对短边偏差有实际影响。厚度、质量及独立真值尺寸仍未知。

A 与 repeat 的已记录相对位姿等于单位变换，印刷特征直接在两个画布上对应。各自顶面点云首帧质心差约 {repeat_centroid:.3f} mm，平面法向相差 {repeated['A_repeat_first_plane_normal_angle_deg']:.2f}°。两次候选顶面使用的边界稍有出入。A→B 依据存档运动学链重算，手眼的实物准确度依旧未获验证。

|片段|检测帧|新观测帧|相邻预测 mask IoU 中位数|掩码中心径向偏差中位数|掩码内支持域有效深度比例中位数|3D 可见点质心径向偏差中位数|
|---|---:|---:|---:|---:|---:|---:|
{chr(10).join(ttable)}

关联器仅使用冻结预测和当前深度。A 连续 10 帧，repeat 连续 9 帧后末帧 {repeat['frame_id']} 漏检。短时状态为 **coasting**，最后的新观测仍为 {repeat['last_observed_frame_id']}，观测龄期约 **{repeat['observation_age_s']*1000:.2f} ms**，当帧掩码、中心与深度为空。片段在此结束，真实恢复未观察到。恢复、连续漏检后失效和重初始化由独立软件用例验证。A 与 repeat 的掩码域深度中位数都约 226.9 mm。

## 3. B 视点的几何、检测与跟踪

|能力|核验证据|
|---|---|
|几何可观测性|包装在画面内，有可匹配的印刷细节和约 0.16 m 的深度面。B 首帧内缩几何域有效比例超过 99%，无 YOLO 输入也能离线拟合|
|语义可检测性|B 冻结预测 0/10 接收。额外定向复核 10 帧 B、一次 A 首帧阳性与 repeat 末帧。B 和 repeat 末帧在阈值和 NMS 后均返回零框、零实例掩码。A 首帧输出与旧掩码逐像素一致|
|视觉关联|B 始终处于 no_detection，没有观测可初始化 track，故 B 的掩码抖动和关联精度不可用|
|真实几何准确性|缺少独立手眼、尺度和图像标靶，单一可见平面不约束完整物体 6D 位姿|

YOLO 接收的是冻结整帧 RGB。深度、手眼与投影残差均未进入模型。B 的已知故障发生在模型的冻结输出阶段，外观、透视、背景、边界与训练覆盖因素尚不能分离。B 测得的几何残差和语义漏检不能合并为一个失败率。历史三段静止长度也不够估计真实退化的通用模型。

## 4. 验收与交付

- G1 数据与坐标链通过软件复算。跨视点实物外参仍待独立校准。
- G2 已复现尺寸、残差和 A/repeat 重复性，确认跨视点轮廓定义的影响。完整几何准确度与剩余残差成因仍待实测。
- G3 静态状态和数据接口已通过。B 不能初始化，实际动态跟踪与丢失恢复仍未验收。
- G4 30 帧复核包及 LabelMe 空模板均标 pending_review。真实语义精度、召回率和绝对位姿误差暂不可评价。相邻 mask IoU、深度与中心等为描述性稳定性。
- G5 论文图 12 张，两种格式独立重建共 {checks['figure_pairs']} 个文件逐字节一致。父工程及历史文件 {checks['frozen_files']} 项复核零变化。原始证据与脚本关联见各 manifest 和 carton02_data_lineage.csv。早期几何诊断稿保存在 results/geometry_trial01，结果以最终保留校验的计算为准。

接下来需要带独立参考的手眼/配准标定，同一实物多边尺寸和重量测量，以及包含 B 类视点的独立人工标注与同步连续样本。动态门槛及所需测量详见后续动态验证门槛报告。本轮结束于静态验证，未启用新物理仿真、实机、训练或正式实验。
"""
    write_report(root/"reports/CARTON-02_跨视点几何一致性与静态跟踪验证报告.md",report)

    write_report(root/"reports/CARTON-02_后续动态验证门槛.md", """# CARTON-02 后续动态验证门槛

**当前暂缓进入动态视觉验证。** A 和 repeat 支持固定视点约 0.6 秒的研究观察。预计会经过的 B 类视点仍有语义观测间断，跨视点投影缺少独立准确度参考。本轮结果可用来定义下一阶段的采集和评价接口。

|维修返回后待测项|需要获得的证据|
|---|---|
|独立手眼与内参|固定带尺度的非共线标靶，跨多个关节姿态、工作距离与图像位置，使用留出的姿态量化重投影及基坐标误差。验算 SDK 深度对齐边界的偏差与重复性|
|实物几何与静置|同一包装的标识、尺量长宽高、角点物理定义、重量、固定参考坐标。检查跨段物体与桌垫是否移动，估计各测量误差|
|语义观测|对预期工作范围中的 A/B 类视角补采独立片段，覆盖距离、旋转、光照、背景、遮挡。先完成可见顶面与全可见实例标注，再按整段和实例留出评估，冻结检测配置记录候选阶段|
|短间断和恢复|连续真实 RGB-D 与关节同步记录，具有中间单帧漏检、多帧漏检和返回可见的样本；分别评价新观测、内部保持、重建 ID 与错误关联|
|单段时间和质量|记录设备曝光时钟或可标定的时间映射、主机接收/发布、帧号差、图像同刻姿态、支持域、配对偏差，长期链路样本用于评估帧龄和失视|
|接触阶段|待上述非接触验证后再同步采集触觉、夹爪、关节与视觉。以独立测量评价接触和滑移|

研究接口在 results/tracking/frame_metrics.csv。每次 burst 用独立时钟原点和空关联状态，以 source stamp_ns、frame_id 和 track_id 标识记录。新观测暴露当帧预测掩码、框、置信度、支持/有效像素和可见点质心。内部 coasting 只保留身份、last_observed_frame_id、observation_age_s 和 track_age_s。lost 与 no_detection 区分曾初始化后失效和从未初始化。未来如增加预测输出，需要独立字段和过期标志。时序和几何真值必须有自己的数据来源和接口。
""")


def seal(root):
    verify(root)
    figures = figure_checks(root)
    inputs = input_checks(root)
    assert not inputs["changed"] and inputs["production_head_matches"] and inputs["production_status_matches"], inputs
    metrics = metric_checks(root)
    checks={**inputs, **metrics,"figure_pairs":figures["pairs"],"figure_lineage_rows":figures["lineage_rows"]}
    write_json(root/"results/delivery_validation.json",checks)
    create_reports(root,checks)

    geometry_dirs = ["results/camera","results/cross_view","results/reprojection","datasets/geometry"]
    analysis = [root/"scripts"/s for s in ("camera_audit.py","measure_geometry.py","test_geometry.py","sdk_sse_audit.py")]
    analysis.extend(root.glob("scripts/*alignment_sensitivity.py"))
    artifacts = [p for d in geometry_dirs for p in (root/d).rglob("*") if p.is_file()]
    write_json(root/"carton02_geometry_manifest.json", {"schema":"carton02_geometry_v1","scope":"historical visible-surface and frozen TF",
        "views":["A","repeat","B"],"frames":30,"geometry_records":90,"seed":20261118,
        "independent_metrology":False,"full_6D_verified":False,"calibration_optimized":False,
        "sources_index":["source_snapshot/frozen_inputs.json","results/camera/source_hashes.json",
                         "results/cross_view/geometry_inputs.json"],"files":relative_hashes(root,analysis+artifacts)})
    exclusions = {".git","__pycache__","ultralytics","torch","cache"}
    file_hashes=relative_hashes(root,[p for p in root.rglob("*") if p.is_file()
                   and not exclusions.intersection(p.relative_to(root).parts)
                   and not any(part.startswith("matplotlib-") for part in p.relative_to(root).parts)])
    manifest_path=root/"carton02_experiment_manifest.json"
    write_json(manifest_path,{"schema":"carton02_experiment_v1","version":root.name,
        "storage_binding":"source_snapshot/storage_binding.json","prior":str(PRIOR),
        "historical_sources":"source_snapshot/frozen_inputs.json","geometry":"carton02_geometry_manifest.json",
        "tracking":"carton02_tracking_manifest.json","figures":"carton02_figure_manifest.json",
        "lineage":"carton02_data_lineage.csv","delivery_checks":"results/delivery_validation.json",
        "camera_frames":30,"replayed_prediction_frames":30,"B_stage_diagnostic_model_calls":12,
        "camera_test_passed":metrics["camera_passed"],"geometry_test_passed":metrics["geometry_unit_passed"],
        "tracking_test_passed":metrics["tracking_unit_passed"],
        "GT_semantic_ready":False,"physics_steps":0,"hardware_connected":False,"network_training":False,
        "E01_started":False,"E02_started":False,"physical_validation":"HOLD","files":file_hashes})
    with (root/"SHA256SUMS").open("x") as stream:
        file_hashes[manifest_path.name]=sha(manifest_path)
        for path,h in sorted(file_hashes.items()):
            stream.write(f"{h}  {path}\n")
    print(json.dumps(checks,ensure_ascii=False))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    seal(p.parse_args().root.resolve(strict=True))
