"""Create the CARTON-01 scientific deliverables from saved results."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import os
import subprocess

import numpy as np


def sha(p):
    h = hashlib.sha256()
    with p.open("rb") as stream:
        for piece in iter(lambda: stream.read(1024*1024), b""):
            h.update(piece)
    return h.hexdigest()


def read(p):
    return json.loads(p.read_text())


def md(p,text):
    with p.open("x") as stream:
        stream.write(text.strip()+"\n")


def write_csv(path, rows):
    with path.open("x", newline="") as stream:
        output = csv.DictWriter(stream, fieldnames=list(rows[0]))
        output.writeheader()
        output.writerows(rows)


def finalize(root):
    baseline = read(root/"source_snapshot/baseline.json")
    changed = [p for p,h in baseline["files"].items() if sha(Path(p)) != h]
    old_repo = "/home/zhuyupei/alicia_wa_full"
    env = dict(os.environ, GIT_OPTIONAL_LOCKS="0")
    git_status = subprocess.check_output(["git","-C",old_repo,"status","--porcelain=v1"], env=env, text=True)
    git_commit = subprocess.check_output(["git","-C",old_repo,"rev-parse","HEAD"], env=env, text=True).strip()
    integrity = dict(protected_count=len(baseline["files"]), changed=changed,
                     git_status_matches=git_status==baseline["original_repo_git_status"],
                     git_commit_matches=git_commit==baseline["original_repo_commit"])
    md(root/"reports/parent_integrity.json",json.dumps(integrity,indent=2,ensure_ascii=False))
    data = read(root/"results/yolo_domain_comparison/summary.json")
    geom = read(root/"results/geometry/geometry_summary.json")
    real = read(root/"datasets/carton_predictions/real/predictions.json")
    sim = read(root/"datasets/carton_predictions/simulation/predictions.json")
    real_stats = []
    for label in ("A", "repeat", "B"):
        key = next(k for k in data["real_by_burst"] if k.startswith(label+"_"))
        v = data["real_by_burst"][key]
        conf = f'{v["confidence_median"]:.3f}' if v["confidence_median"] is not None else "—"
        overlap = f'{v["adjacent_prediction_overlap_median"]:.3f}' if v["adjacent_prediction_overlap_median"] is not None else "—"
        depth = f'{v["mask_supported_depth_median_m"]*1000:.1f}' if v["mask_supported_depth_median_m"] is not None else "—"
        real_stats.append(f'|{label}|{v["detected"]}/{v["sample_count"]}|{conf}|{overlap}|{depth}|')
    n_sim = len(sim)
    sim_detected = sum(t["status"]=="detected" for t in sim)
    sim_rows = []
    for row in data["simulated_proxy"]:
        conf = f'{row["confidence"]:.3f}' if row["confidence"] is not None else "—"
        sim_rows.append(f'|{row["sample_id"]}|{row["status"]}|{conf}|{row["visible_proxy_pixels"]}|')
    real_rows = ["|历史视点|有效预测掩码|检出置信度中位数|相邻预测掩码重叠中位数|预测域深度中位数 mm|",
                 "|---|---:|---:|---:|---:|"]+real_stats
    history_graphics = "详见 `results/geometry/A_manual_top_corners.png` 和 `B_manual_top_corners.png`"
    identity = """图中可见蓝绿配色和 DOUBLEMINT 字样，历史交接文本称目标为“桌面口香糖盒”。据此建立候选 ID `CARTON_REAL_001`。A、repeat、B 样本属于同一记录场景，外观一致，归入同一候选。具体 SKU、包装内容和实际物理实例序列号均无独立凭据。"""
    md(root/"documentation/objects/CARTON_REAL_001.md",f"""# CARTON_REAL_001

{identity}

`datasets/carton_real/index.json` 保留已核验的真实 RGB、矫正未滤波深度、原始文件路径和 SHA256。原生 Z16、对齐深度、处理后深度和配对信息留在历史源目录，索引赋予了相同试次关联。历史相机原生 640×480，分析画布 653×489。D405 深度比例尺约 0.1 mm/count。

A 和 B 的可见顶面长边来自人工角点射线与局部深度平面交点。条件性长度约 78.4 mm。短边估计 A 约 25.3 mm、B 约 28.1 mm。顶面到支持面距离受支持区选取和倾角影响，厚度、质量、运动惯量、摩擦和完整物体六自由度位姿仍未知。{history_graphics}。

冻结模型类别为 `0: carton`，A 10/10、repeat 9/10、B 0/10。训练集中是否出现此实物仍未知。适合可见面渲染和视觉对照。真实几何对应的动力试验入口暂未满足条件。
""")
    write_csv(root/"documentation/carton_object_inventory.csv",[dict(object_id="CARTON_REAL_001",
        object_name="DOUBLEMINT印刷口香糖包装候选", source_image_paths="datasets/carton_real/index.json",
        rgbd_paths="datasets/carton_real/index.json", depth_available=True, native_depth_available=True,
        yolo_class_id=0,yolo_class_name="carton",yolo_model_hash=real[0]["yolo_weights_sha256"],
        yolo_detection_status="A10/10 repeat9/10 B0/10",
        real_dimensions="可见面长边约78.4mm；短边25.3/28.1mm；厚度未知",
        dimension_source="C_RGBD条件估计，人工角点及深度平面",
        dimension_uncertainty="±3px敏感性长边约76–81mm；实测标定系统偏差未知",
        mass="unknown",mass_source="unavailable",cad_available=False,mesh_available=False,
        pointcloud_available="局部RGBD解投影见 results/geometry",instance_identity="同场景视觉候选；SKU和物理实例未独立核验",
        training_membership="unknown",simulation_suitability="G0可见面静态渲染",
        evidence_level="C尺寸估计，仅可见面近似；模型G0",notes="历史报告见source_snapshot")])
    md(root/"reports/CARTON-01_模型证据等级报告.md",f"""# CARTON-01 模型证据等级

{identity}

|尺寸证据|核验结果|
|---|---|
|A 实际尺量|未找到与候选物体可绑定的长宽高或质量|
|B 可信产品规格|包装品牌可辨，缺少能将规格绑定到该包装的 SKU 或条码|
|C 有尺度 RGB-D|A、B 条件性看见面估计，详见 `results/geometry/geometry_summary.json`|
|D 单张 RGB 外观|用于颜色、文字、轮廓与角点观察|
|E 人工假设|仅限照明、颜色和静态平面重建条件，全部见模型清单|

|域|A 长×短 mm|B 长×短 mm|
|---|---:|---:|
|矫正未滤波|{geom[0]['long_mm_min_median_max'][1]:.2f} × {geom[0]['short_mm_min_median_max'][1]:.2f}|{geom[2]['long_mm_min_median_max'][1]:.2f} × {geom[2]['short_mm_min_median_max'][1]:.2f}|
|SDK 原生|{geom[1]['long_mm_min_median_max'][1]:.2f} × {geom[1]['short_mm_min_median_max'][1]:.2f}|{geom[3]['long_mm_min_median_max'][1]:.2f} × {geom[3]['short_mm_min_median_max'][1]:.2f}|

重复帧使用固定手工角点。±3 px 敏感性约长 76–81 mm、短 22–30 mm，包含标点和深度平面条件影响。相机绝对尺度、手眼和跨视图配准的系统误差仍未知。局部桌面区选择会显著改变厚度代理。

可见面尺度可作为 G1 级的条件性近似证据。交付的 MuJoCo 资产属于 **G0 静态可见表面**，通过纹理与开放顶面表现包装外观。没有完整壳体或通过实测验收的 G2/G3 对象模型。坐标、输入 A 模型、腕部相机、目标材质和实际渲染记录见 `carton_model_manifest.json`。
""")
    md(root/"reports/CARTON-01_YOLO视觉域一致性分析.md",f"""# CARTON-01 YOLO 视觉域一致性

真实与仿真统一使用冻结的 `0: carton` 分割权重、原生产接收口径、原尺寸 BGR、imgsz 640、conf .50、IoU .45 和 CPU 推理。A 首帧 5009 像素掩码与 P3-R 存档逐像素一致，置信度复现。全部结果按样本保存来源、框、掩码面积及耗时。

{chr(10).join(real_rows)}

相邻掩码重叠比较的是一次静止采集内的预测重复性。B 视点目标整体在画面内而 10 帧均没有通过原接收规则。真实图只有现场标签、人工顶面点和预测结果，真实分割 IoU、准召率与实例外泛化仍未评估。

|静态仿真样本|接收状态|置信度|可见代理像素|
|---|---|---:|---:|
{chr(10).join(sim_rows)}

本轮仿真有效掩码 {sim_detected}/{n_sim}。代理表面掩码用于离线投影比较，检测器直接读取原渲染 RGB。若同源 A 纹理产生检出，仍只说明本次自重投影设置下产生输出。纹理来自 A 原图且桌面、包装侧面和真实阴影仍存在差异。B 是相机视角对照，缺少独立复测的全场景对应。

旧 P3-R 三种参数原语共 0/177 接收，直接引用冻结记录。已验证的是同权重同阈值下，真实 A 与 B 的接收结果不同，且旧原语在当时视域条件下没有通过。B 画面内目标更大，单凭小目标解释不了这组真实差异。外观、光照、边界、视角、目标位置、背景与训练覆盖可能共同影响结果。各静态对照提供单次局部诊断，无法从三组短序列或历史 177 次失败认定唯一因素。历史 wrapper 对原模型无框和掩码不合格等统一给出空结果，旧 0/177 无法回溯到原始框计数。

本地发现 1021 张候选训练来源 RGB。文件夹 positive/negative/low_sample 表示采集组。缺少与该权重绑定的标注、训练切分、数据 YAML、训练日志及成员清单。实际训练对象和历史真实包装是否重叠均未知。详见 `results/model_source/`。
""")
    md(root/"reports/CARTON-01_正式E01启动条件评估.md",f"""# CARTON-01 正式 E01 启动条件评估

**正式 E01 启动条件未满足。** 本轮具备历史候选对象、可见面尺度估计、同参数真实与仿真推理和复查材料。缺少同一实物的外部尺寸与质量记录、跨视图标定验收、具备独立标注的动态分割与关联验证。

|观测信息|当前证据和边界|
|---|---|
|目标出现、二维框与掩码|真实 A 和 repeat 的检出支持固定视点短时观察，B 连续漏检|
|可见面深度|支持域与预测掩码内可统计局部中位深度和有效比例，A/repeat 检出帧中位距离约 227 mm|
|可见面局部方向与位置|有有效深度时可从可见像素解投影并估算表面质心或平面方向，隐藏物体中心与完整姿态缺少约束|
|运动中关联、速度与稳定性|本轮真实记录是三个静止 burst，A 到 B 之间无连续动态记录。既有 P3-R 三种原语给出动态负例|
|初触、单侧或双侧接触及夹持力|需要独立标定的触觉阵列与夹爪反馈，视觉可见性/目标位移只能提供辅助线索|
|滑移、压力分布、接触稳定性|宜联合触觉与夹爪反馈，滑移需动态标注和独立验证。MuJoCo 数值接触不能替代已标定实测触觉|
|完全遮挡、隐藏几何和物体全姿态|视觉输出应标缺失或低可信。触觉只约束接触部位，需要多视角、几何先验或融合才能进一步恢复|

正式 E01 前先为实物登记条码或独立标识，用尺量记录三边并称重，核验腕部手眼，在接近、首次接触、闭合、保持和撤离阶段采集同步真实 RGB-D、关节、夹爪和触觉，预先划分训练与测试实例。为动态视觉验证标注检测漏失和遮挡事件以及手工真值掩码。先验证非接触段分割和关联，再验证接触段融合。修复返回后的数据仍是 D405 绝对误差、域内噪声与时序标定的必要基础。
""")
    md(root/"reports/CARTON-01_真实对象与仿真模型对应研究报告.md",f"""# CARTON-01 真实对象与仿真模型对应研究报告

**已找到可追溯的真实包装候选与可见面尺度。当前只达到静态外观对应和局部视觉对照的证据等级。** {identity}

1. **真实尺寸。** 独立人工角点与原生/矫正未滤波深度均给出约 78.4 mm 的顶面长边。短边 A 约 25.3 mm、B 约 28.1 mm。厚度、质量及可信完整长宽高目前不能确认。已建立 G0 MuJoCo 可见面代理，并记录 G1 条件性尺度依据。
2. **真实与仿真 YOLO。** 真实 A 10/10、同姿态重复 9/10、B 0/10。冻结 A 首帧掩码与旧记录相同。新静态仿真 {sim_detected}/{n_sim} 检出，旧三类合成原语 0/177。静态仿真包含同源纹理、照明、无纹理及不同记录视角对照，单项结果见视觉域报告。
3. **动态分割与跟踪。** 尚未证实。真实采集没有覆盖连续运动，B 视点漏检，物体尺寸与跨视图位姿仍不可靠。按任务门控，本轮停在静态对照，不执行 CARTON-01 动力推进。A/repeat 的相邻掩码重复性只支持静止短时观察。
4. **视觉与触觉。** 在检出的视点，可记录二维框、掩码和有支持的局部深度。可见面方向与质心仍是条件性估计。初触与双侧接触、压力分布、接触后稳定性和滑移需同步触觉与夹爪反馈验证。完整遮挡时须将视觉观测登记为不可用，隐藏几何与全姿态还需额外证据。

|检查|结论|
|---|---|
|C1 真实对象|有可追溯 30 帧 RGB-D 和历史对象称谓。SKU、质量及尺量缺失|
|C2 几何模型|G0 可见面静态模型，G1 条件性尺度。完整物理参数缺失|
|C3 相机|校正栅格与记录内参对齐。完整手眼和对象位姿对应仍待独立核验|
|C4 YOLO|冻结同配置运行真实、仿真对照。真实无人工真值，动态有效性未过|
|C5 科研材料|新版本保留实际资产、结果及输入哈希。图表见 figures/carton 与对应清单|

源工程与 P3-R 抽核 {integrity['protected_count']} 项。内容差异 {len(changed)}，原机器人仓库状态基线匹配 {integrity['git_status_matches']}。本轮到 CARTON-01 验收点停止。
""")
    frozen = subseq = sorted({x["yolo_weights_sha256"] for x in real+sim})
    model_refs = {str(p.relative_to(root)):sha(p) for p in (root/"models/carton").rglob("*") if p.is_file()}
    md(root/"carton_model_manifest.json", json.dumps(dict(model_grade="G0",
        visible_surface_geometry_evidence="C; conditional G1 scale evidence for visible plane",
        collision_geometry=None,mass=None,inertia=None,friction=None,
        fixed_reference_A_sha256="2f7b9f6f3d5226adaa7f3b6eb83c9042592a870ecafd141da13bc647f7a808ea",
        asset_files=model_refs,zero_mj_steps=True,source_scope="static visual only"),ensure_ascii=False,indent=2))
    experiment = dict(version=root.name, model_manifest="carton_model_manifest.json", real_records=len(real),
        static_records=n_sim, actual_new_physics_steps=0, weight_hashes=frozen,
        prediction_files=["datasets/carton_predictions/real/predictions.json",
                          "datasets/carton_predictions/simulation/predictions.json"],
        summary="results/yolo_domain_comparison/summary.json", data_integrity=integrity,
        old_p3r_negative_control=data["old_primitive_negatives"], dynamic_gate=data["dynamic_gate"],
        E01_started=False,E02_started=False,network_training=False,historical_data_overwritten=False)
    experiment["files"] = {str(p.relative_to(root)):sha(p) for p in sorted(root.rglob("*"))
              if p.is_file() and ".git" not in p.parts and "logs" not in p.relative_to(root).parts
              and "figures" not in p.relative_to(root).parts and p.name!="carton_experiment_manifest.json"}
    md(root/"carton_experiment_manifest.json",json.dumps(experiment,indent=2,ensure_ascii=False))
    md(root/"SHA256SUMS", "".join(h+"  "+p+"\n" for p,h in experiment["files"].items()))
    print(json.dumps(dict(model_grade="G0", static=n_sim, sim_detected=sim_detected,
        real_detected=sum(t["status"]=="detected" for t in real), manifest_files=len(experiment["files"]),
        parent_integrity=integrity),ensure_ascii=False))


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    root=parser.parse_args().root.resolve(strict=True)
    from storage_guard import verify
    verify(root)
    finalize(root)
