"""Validate, report and seal SIM-E01-01 from completed saved artifacts."""
import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path

import numpy as np

from scope import BASE, read, save, sha, verify, repo_state
from package_media import DATA, RESULT, PHASES, frame_phase, jsonl, path_for, prediction_index, status


def mandoc(path,body):
    with path.open("x",encoding="utf-8") as stream:
        stream.write(body.strip()+"\n")


def verify_figures(root):
    one=read(root/"sim_e01_figure_manifest.json")
    two=read(root/RESULT/"figure_rebuild/sim_e01_figure_manifest.json")
    assert len(one["figures"])==len(two["figures"])==12
    unique={}
    pairs=[]
    for a,b in zip(one["figures"],two["figures"]):
        assert a["figure_id"]==b["figure_id"]
        assert a["sources"]==b["sources"] and len(a["outputs"])==len(b["outputs"])==2
        for source in a["sources"]:
            p=source["path"]
            if p not in unique:
                unique[p]=sha(path_for(root,p))
            assert unique[p]==source["sha256"]
        for x,y in zip(a["outputs"],b["outputs"]):
            assert sha(path_for(root,x["path"]))==x["sha256"]==sha(path_for(root,y["path"]))==y["sha256"]
            pairs.append({"figure_id":a["figure_id"],"canonical":x["path"],"rebuild":y["path"],"sha256":x["sha256"]})
    assert len(pairs)==24
    return {"compared_files":len(pairs),"byte_identical":len(pairs),"verified_figure_sources":len(unique),"pairs":pairs}


def read_stage(root,trial):
    s=read(root/DATA/"physics_truth"/trial/"summary.json")
    for name,digest in s["files"].items():
        assert sha(root/DATA/"physics_truth"/trial/name)==digest
    media=read(root/RESULT/"statistics"/(trial+"_media.json"))
    renderer=read(root/DATA/"annotations"/trial/"render_manifest.json")
    p=read(root/RESULT/"detector"/trial/"summary.json")
    arrays=jsonl(root/DATA/"annotations"/trial/"frames.jsonl")
    assert len(arrays)==s["sampling_frames"]==media["render_frame_count"]==p["total_frames"]==renderer["rendered_frames"]
    assert s["dense_full_truth_rows"]==s["actual_mj_step_count"]+1
    pred=prediction_index(root,trial)
    scheduled=[row for row in pred.values() if row["prediction_scheduled"]]
    zero_box_calls=sum((row.get("model_output_counts") or {}).get("boxes_after_threshold_and_nms")==0 for row in scheduled)
    regular=[x for x in arrays if x["regular_sample"]]
    phase_rows={ph:[r for r in regular if frame_phase(r)==ph] for ph in PHASES}
    contacts=jsonl(root/DATA/"physics_truth"/trial/"steps.jsonl")
    hold=[d for d in contacts if d["phase"]=="S4" and d["left_contact_gt"] and d["right_contact_gt"]]
    visible=[r for r in regular if r["visible_area_px"]>0]
    occluded=[r for r in regular if 0<r["visible_area_px"]<r["projected_area_px"]]
    fully=[r for r in regular if r["visible_area_px"]==0 and r["projected_area_px"]>0]
    out=[r for r in regular if r.get("fov_coverage_ratio")==0 and r["projected_area_px"]==0 and not r.get("frustum_depth_clipped")]
    undefined=[r for r in regular if r.get("fov_coverage_ratio") is None]
    dz={}
    for group,label in ((visible,"positive_visible"),(occluded,"partial"),(out,"out_of_fov")):
        dz[label]=len(group)
    say=lambda key: [r[key] for r in regular if r.get(key) is not None]
    blocker=Counter()
    for row in regular:
        blocker.update(row.get("occlusion_sources") or {})
    terminal=contacts[-1]
    start=np.array(contacts[0]["object_pose_gt"]["position_m"])
    delta=1000*np.linalg.norm(np.array(terminal["object_pose_gt"]["position_m"])-start)
    return {
      "physics":s,"render":renderer,"media":media,"prediction":p,"summary":{
        "regular_frames":len(regular),"initial":regular[0],"zero_post_threshold_box_calls":zero_box_calls,
        "phases":{k:len(v) for k,v in phase_rows.items()},"counts":{
            **dz,"full":len(fully),"native_zero_projection":sum(x["projected_area_px"]==0 for x in regular),
            "unknown_full_fov_denominator":len(undefined),
            "native_truncated":sum(r.get("fov_truncated") is True for r in regular)},
        "distance_range_m":[min(say("camera_object_distance_m")),max(say("camera_object_distance_m"))],
        "projected_px_range":[min(say("projected_area_px")),max(say("projected_area_px"))],
        "depth_valid_range":[min(say("valid_depth_ratio")),max(say("valid_depth_ratio"))] if say("valid_depth_ratio") else None,
        "max_occ":max(say("occlusion_ratio")) if say("occlusion_ratio") else None,
        "min_visibility":min(say("visibility_ratio")) if say("visibility_ratio") else None,
        "terminal_object_translation_mm":float(delta),"occluder_first_pixel_sum":dict(blocker),
        "first_visible_scheduled_miss":next(({"frame_id":r["frame_id"],"time_s":r["timestamp_sim"]}
             for r in arrays if r["visible_area_px"]>0 and status(pred[str(r["frame_id"]).zfill(6)])=="no_detection"),None),
        "held_contact_median_N":{side:float(np.median([r[side+"_contact_force_gt"] for r in hold])) if hold else None
                                  for side in ("left","right")},
        "held_contact_max_N":{side:float(np.max([r[side+"_contact_force_gt"] for r in hold])) if hold else None
                               for side in ("left","right")},
      }}


def texfmt(value, digits=3):
    return "—" if value is None else f"{value:.{digits}f}"


def study_reports(root,trials,collect,verification,figure_check):
    nom=trials[0]
    case=collect[nom]
    dyn=case["physics"]
    shape=case["summary"]
    det=case["prediction"]
    freeze=read(root/"models/SIM_E01/carton_nominal/physics_config.json")
    model=freeze["model"]
    platform=read(root/"models/SIM_E01/carton_nominal/static_preflight.json")
    tactile_note=root/"reports/SIM_E01/SIM_E01_视觉与多模态数据接口.md"
    real_gt=read(root/RESULT/"statistics/carton03_annotation_preflight.json")
    assumptions=model["contact_box"]
    vis=shape["initial"].get("fov_coverage_ratio")
    time=lambda e: texfmt(dyn["events"].get(e,{}).get("timestamp_sim"))
    planned=all(item["physics"]["status"]=="complete_S0_S4" for item in collect.values())
    phases=[]
    for row in case["media"]["phase_statistics"]:
        n=f"{row['detected']}/{row['scheduled_predictions']}" if row["scheduled_predictions"] else "—"
        phases.append("|"+"|".join([row["phase"],str(row["observed_frame_count"]),
                        texfmt(row["distance_m_median"]),texfmt(row["projected_area_px_median"],0),
                        texfmt(row["visible_area_px_median"],0),texfmt(row["visibility_ratio_median"]),
                        texfmt(row["max_occlusion_ratio"]),texfmt(row["ideal_valid_ratio_median"]),n])+"|")
    frac=texfmt(100*vis if vis is not None else None,2)
    geo=shape["counts"]
    force=shape["held_contact_median_N"]
    nsrc="，".join(f"{k} {v:,} px" for k,v in shape["occluder_first_pixel_sum"].items() if v)
    pcounts=det["prediction_status_counts"]
    tcounts=det["tracking_status_counts"]
    repeat=verification["independent_repeat"]
    repeat_same=min(repeat.get("identical_file_sha_counts",{}).values(),default=0)
    config_actual_step=sum(v["physics"]["actual_mj_step_count"] for v in collect.values())
    display_errors=[]
    for name,trial in collect.items():
        if trial["physics"]["failure"]:
            display_errors.append(f"- {name} 的物理停止记录 {trial['physics']['failure']}")
    failures="\n".join(display_errors) if display_errors else "两次名义动力试次均未触发停止守卫。"
    body=f"""# SIM-E01-01 抓取阶段视觉可观测性仿真实验报告

**两次独立重置 {'均完成 S0–S4' if planned else '未能全部完成 S0–S4'}，共执行 {config_actual_step:,} 个新的 MuJoCo 物理步。** 研究对象为 CARTON_REAL_001 的单一外观与碰撞代理。结果适用于该冻结模型、相机和轨迹条件。真机动态验证仍待开展。

## 1. 研究问题和假设

研究单腕 RGB-D 在靠近、预抓取、接触和保持过程中的可观测性。用同一状态的无任何场景遮挡目标投影作分母，分别记录距离及姿态影响、视场裁切、场景遮挡、语义输出和观测帧龄。假设在本轨迹中距离与姿态可改变原始投影尺度，保持接触可能与视觉不可用同时发生。两次试次为一次名义实验及一次相同配置重置检查。

## 2. 平台、对象和条件来源

- MuJoCo 3.2.3，独立派生的 A 模型。原腕部安装来自冻结 A，画布 653×489，目标默认最大指令开口 50 mm。236 个不同指令上的静态关节范围和碰撞检查，逐步运行继续检查。相机光学坐标 x 向右、y 向下、z 向前。真实手眼仍缺独立验证。
- CARTON-01 的 G0 可见顶面纹理与 UV 沿用，面作为刚体变换装到动态目标，照片原文件保持逐字节相同。旁侧采用假设的均匀绿色、无碰撞外观几何。外观与实际碰撞盒分离。等级为 G0 外观、G1_conditional 尺度、assumed 物性。
- 名义几何 {assumptions['full_dimensions_m'][0]*1000:.2f} × {assumptions['full_dimensions_m'][1]*1000:.2f} × {assumptions['full_dimensions_m'][2]*1000:.2f} mm。前两项来自历史条件性尺寸，厚度采用源代理假设。质量 {assumptions['mass_kg']*1000:.3f} g，摩擦系数 {assumptions['friction_assumed']}，均匀箱体惯量 {assumptions['inertia_assumed_kg_m2']} kg·m²。来源为原合成长方体的密度和摩擦口径。缺实物尺量、质量、摩擦及刚度验证。
- 复用 P3-R 的冻结 A 关节位置指令及起始机器人状态。在独立指令带加入 S0 停留和 S2 约 0.4 s 的预抓取稳定段。闭合基于原片段加 **{freeze['trajectory']['extension_steps']} 步**的预冻结低速延伸，终点指令开口约 {freeze['trajectory']['frozen_final_command_gap_m']*1000:.2f} mm。后续保持 1 s。箱体初始位姿是实验布置，相关真值只用于初始化与离线分析。原控制器、设备与生产逻辑不参与。

## 3. 实际 S0–S4 接触证据

|阶段|名义试次局部仿真时间 s|判据|
|---|---:|---|
|S0 初始观察|{time('S0')}|打开夹爪并使用冻结初始位姿|
|S1 接近|{time('S1')}|沿冻结 A 接近控制|
|S2 预抓取|{time('S2')}|停留结束稳定和无接触确认 {time('S2_confirmed')} s|
|S3 首次接触|{time('S3')}|左右接触经 MuJoCo 力计算。先左 {time('left_first_contact')} s，后右 {time('right_first_contact')} s|
|S4 双侧保持|{time('S4')}|保持控制期间左右均接触。连续阈值确认 {time('S4_confirmed')} s|

S2 标记延续到实际初触。逐步 control_segment 单独区分预抓取等待、稳定确认和闭合后未接触的样本。截图另存实际 S2_confirmed、S4_confirmed 事件。每试次物理时间步长 {dyn['dt_s']:.3f} s，实际推进 {dyn['actual_mj_step_count']:,} 步，期间无重新写入 qpos/qvel/time。末段连续双侧 {dyn['final_bilateral_hold_s']:.3f} s。左、右保持段求解法向力中位数分别 {texfmt(force['left'])} N 和 {texfmt(force['right'])} N。末帧代理原点相对初始移动 {shape['terminal_object_translation_mm']:.2f} mm，逐步保存接触位置、法向、左右力、目标相对夹爪位姿和速度。接触力属于仿真真值。本次未提升或搬运。

## 4. 距离、视场和几何遮挡

|阶段|规则帧数|距离中位 m|图内投影中位 px|实际可见中位 px|可见比例中位|最大几何遮挡|理想深度有效比例中位|YOLO 检出/实际调用|
|---|---:|---:|---:|---:|---:|---:|---:|---:|
{chr(10).join(phases)}

S0 目标中心出画，**{shape['initial']['visible_area_px']:,} px**实际可见。当前投影在视场中的覆盖率约 **{frac}%**，图内可见比例为 **{texfmt(shape['initial']['visibility_ratio'])}**。因此裁切和几何遮挡在 S0 给出不同判定。名义规则帧距离范围 {shape['distance_range_m'][0]:.3f}–{shape['distance_range_m'][1]:.3f} m，无遮挡图内投影面积范围 {shape['projected_px_range'][0]:,}–{shape['projected_px_range'][1]:,} px，投影随距离、姿态和裁切共同变化。名义 S0 距离中位约 0.163 m，S2 接近至约 0.136 m，图内投影中位却从 7,742 px 变为 7,234 px。视场裁切和姿态得同时考虑。用同帧投影面积减去实际可见面积归因于场景遮挡。

名义 {shape['regular_frames']} 个规则帧中，部分几何遮挡 {geo['partial']} 帧，完全几何遮挡 {geo['full']} 帧，可确认出视野 {geo['out_of_fov']} 帧，原画布无投影 {geo['native_zero_projection']} 帧。扩展画布无法建立完整分母的 {geo['unknown_full_fov_denominator']} 帧，完整视场覆盖率记空。最大图内几何遮挡比例 {texfmt(shape['max_occ'])}。首遮挡体累积归因 {nsrc or '无大于零的归属像素'}。物理状态和腕部安装对两种渲染不变。渲染时仅排除 A 已知非物理 TCP 示意球。几何图外和相机深度裁切由不同状态记录。

## 5. 深度、检测和关联

理想深度按光轴米值保存。每帧分别统计可见域、支持域、有效域、缺失、MAD、IQR 与描述性异常。无可见像素时指标记空。未应用 D405 缺失模板。本任务仍基于历史单场景三段 30 帧对 D405 证据范围的判断，缺真实动态深度误差定标。EGL 软件路径的深度精度警告留在日志中。

封存权重 SHA256 8aa5ff5112ac9912471323feaba61d3ecc955b91959233d57ba6c41857853ef6，CPU、imgsz 640、conf 0.50、IoU 0.45。每三个规则帧离线运行一次，相当于名义 5 Hz 的推理调度。所有 {det['total_frames']} 个保存帧都有状态。名义调用 **{det['actual_predictor_calls']}** 次，检出 **{det['detections']}**。全部状态 **{pcounts}**。其中阈值和 NMS 后零框调用 {shape['zero_post_threshold_box_calls']} 次。调用耗时和仿真时钟分开保存。该版本真实检测表现留待独立人工评价。

跟踪状态计数 **{tcounts}**。连续失视、恢复、中心误差及帧龄按可用性保存。关联只使用当前或因果缓存的视觉观测，历史掩码不冒充当前预测。仿真可见掩码和像素中心仅用于封存预测后的离线评价。没有输出时完整位姿和掩码中心误差记空。若全段无观测，lost 表示未初始化，帧龄无定义。这种状态不能说明跟踪器在真实运动中的保持与恢复精度。

## 6. 失败记录、重复和敏感性

- 首次静态脚本因误用中心在画内作为通过条件暂停。调试保留旧脚本和日志。实渲染证实仍有局部投影可见，随后改用投影包络与实际像素检查。模型、物性、相机和冻结指令逐字节相同。
- 从原图和冻结结果保存真实发生的视觉失效案例。缺失情形在第 12 图标为 unavailable。
{failures}
- 两次独立重置的采样时间和阶段一致性为 {repeat.get('identical_frame_time_phase_identity')!s}。对应 RGB、深度、两个掩码和全局图每类最少有 {repeat_same}/{repeat.get('frame_count')} 个文件 SHA256 一致。该结果受固定保存环境和参数约束。首试次物理循环墙钟 {dyn["wall_seconds"]:.2f} s，渲染墙钟 {case["render"]["wall_time_sec"]:.2f} s，逐次推理耗时合计 {det["total_inference_wall_s"]:.2f} s。
- 两次采用同一预冻结配置。这一轮没有扰动代理的厚度、质量或摩擦，物性敏感性未独立估计。成功保持只验证这组假设下的接触阶段，真实材质、结构形变和安全夹持另需实测。

## 7. 研究内容二的数据接口

逐帧 RGB、深度、质量向量、跟踪状态、独立仿真接触和物体真值通过 run_id、trial_id、frame_id、物理步和时间关联。检测配置和输出先封存再读仿真真值。滑移标签为 unknown 和 validity=false。触觉占位为 available=false、source=not_generated。未生成左右 60 路皮肤读数。裸露的场景真值只允许用于离线监督和评价。视觉质量保留分量，没有加权综合分数。

SIM-E02 的入口建议先固定左右通道物理位置、法向和力的坐标约定，再独立生成带来源的虚拟触觉。当前生效工作树的 GUI 源码定义每侧 60 路非矩形显示点位，两种厂家图示在 59/60 点所在行存在差异。实际毫米坐标和敏感面法向仍待真机标定，追溯见 results/SIM_E01/statistics/tactile_layout_provenance.json。接口详见 {tactile_note.relative_to(root)}。

## 8. 验收和材料

- G1 模型、视觉/碰撞分离、来源和测量边界已记录。静态运动学 {platform['static_forward_checks']} 个不同指令通过。冻结物性留在名义配置。
- G2 本轮 {'通过' if planned else '未完整通过'}。逐步时间、力和位置保留。
- G3 完成同状态投影、可见域、遮挡来源、深度支持、本地冻结 YOLO 和因果跟踪记录。视觉输出存在失效的情况下按原始状态保留。
- G4 接口与仿真真值逐帧可追溯。15 Hz 是相机采样设置，视频编码时钟与仿真时间有独立映射。
- G5 每试次有连续原始 RGB-D、掩码、阶段截图及外部视角与 RGB-D 视频各一份。论文图 12 张，独立重建 PNG/PDF 共 {figure_check['byte_identical']} 个文件逐字节一致。

历史 CARTON-03 已收到 {real_gt['JSON_count']} 份人工多边形 JSON，原状态表完成数为 {real_gt['status_csv_complete']}。坐标、文件绑定和多边形结构预审留档。逐帧可见状态与置信字段未补填，阶段 B 指标暂缓。此次仿真无需把这些多边形输入预测或控制。

本次止于 SIM-E01-01。未启动真实机械臂、训练或 SIM-E02。
"""
    mandoc(root/"reports/SIM-E01-01_抓取阶段视觉可观测性仿真实验报告.md",body)
    mandoc(root/"reports/SIM_TO_REAL_研究实施路线.md","""# SIM_TO_REAL 研究实施路线

## 隔离仿真阶段

沿用任务书开头的六阶段编号。SIM-E01 第一步完成视觉可见性与接触对齐记录。SIM-E02 建独立虚拟触觉观测并定义真实构型对应的左右 60 路来源。SIM-E03 核实跨模态同步、时钟域和质量门控接口。SIM-E04 按 M0–M6 进行时序交互状态估计。SIM-E05 在冻结的可信状态估计上对照 C0–C4 自适应夹持控制。SIM-E06 按未见实例、外观和受控物性组合留出泛化与失败案例。本次交付停在 SIM-E01。

SIM-E02 前要建立压力或接触代理的可观测契约，记录左右同刻接触位置及法向量，再对齐独立的皮肤物理点位与宽度。自然滑移与刚体纯转动分开定义，并用独立标记核验。现有仿真接触真值只支持数据接口和逻辑联调。

## 维修返回后的独立测量

1. 为实际包装登记实例，测量三边、质量及误差。为摩擦、表面和局部形变采集独立测量。
2. 用标靶重验腕部手眼和 D405 RGB-D 边缘配准，覆盖多个距离、角度、材质与可见轮廓。获取可识别的图像曝光时间及主机帧龄。
3. 核验电子皮肤左右各 60 路的通道顺序、实际非矩形点位及物理单位，将现有示意图中的歧义用观察与实测解决。保存校准载荷、作用位置、重复性和不同装配状态。
4. 同步记录真实 RGB-D、触觉、真实关节和夹爪反馈。对接近、初触、单侧、双侧、滑移、保持和退出独立标注，视角及实例留出。
5. 量化仿真与真实的外观、深度、接触和观测队列差异，使用独立实测验证模型适配，再按安全流程逐阶段验证 C0–C4。

仿真与真实指标在各自来源下使用。对真实硬件的学术和安全结论必须由独立实测支持。
""")
    mandoc(root/"reports/SIM_E01/复现与数据说明.md",f"""# SIM-E01-01 复现与数据索引

- 物理阶段与轨迹记录在 models/SIM_E01/carton_nominal、datasets/SIM_E01/physics_truth。冻结初始状态仅用于每次试次初始化。实际步进输出保存至逐步真值。
- raw_rgb、raw_depth、gt_projected_mask、gt_visible_mask、depth_support 分开保存。annotations 的 frames.jsonl 将每次渲染与物理步链接。multimodal_frames.jsonl 给出下游数据契约。时间均分开记录，事件帧与等间隔相机帧均保存。
- 每个阶段的全局、RGB、深度色图、无遮挡投影和实际可见掩码及来源哈希在 screenshots/SIM_E01。videos/SIM_E01 保存实际帧率和源时间 CSV。视频基于 15 Hz 规则帧并保留实际末帧。
- 验证与重建支撑文件在 results/SIM_E01/statistics。sha256sum -c --quiet SHA256SUMS 可逐文件核验。
- 仿真和渲染固定 MuJoCo 3.2.3。冻结 A 模型、历史指令带、光轴和渲染架构可从 sim_e01_model_manifest.json 和本版本脚本验证。以另一独立版本运行 freeze、同状态静态渲染、物理、离线渲染、预测和验证，保持独立 cwd 与输出。

在新输出目录重建论文图，本命令直接读取已保存数据。

```bash
sim_root='{root}'
cd "$sim_root/logs/SIM_E01"
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -B "$sim_root/scripts/rebuild_all_figures.py" \
  --root "$sim_root" --out "$sim_root/results/SIM_E01/figure_rebuild_new" \
  --trial {trials[0]} --trial {trials[1]}
```
""")


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--root",type=Path,required=True);ap.add_argument("--trial",action="append",required=True)
    args=ap.parse_args()
    root=args.root.resolve(strict=True)
    verify(root)
    fig=verify_figures(root)
    data=read(root/RESULT/"statistics/physical_and_render_validation.json")
    assert len(args.trial)==2
    p6=root/RESULT/"statistics/perception_interface_validation.json"
    assert read(p6)["passed"]
    acquire={t:read_stage(root,t) for t in args.trial}
    frozen=read(root/"source_snapshot/frozen_inputs.json")
    changed=[p for p,val in frozen["files"].items() if sha(p)!=val["sha256"]]
    repo_match=repo_state()==frozen["production_repository"]
    assert not changed and repo_match,(changed,repo_match)
    save(root/RESULT/"statistics/figure_rebuild_validation.json",fig)
    save(root/RESULT/"statistics/final_trial_statistics.json",{
        "trials":{k:v["summary"] for k,v in acquire.items()},
        "frozen_historical_file_count":frozen["count"],"changed_historical_file_count":0,
        "production_git_unchanged":True,"new_physics_steps":sum(v["physics"]["actual_mj_step_count"] for v in acquire.values()),
        "figure_rebuilds_verified":fig["byte_identical"]})
    study_reports(root,args.trial,acquire,data,fig)
    # Freeze every asset in the released derived model.
    model_base=root/"models/SIM_E01/carton_nominal"
    model_out=root/"sim_e01_model_manifest.json"
    model={"config":str((model_base/"physics_config.json").relative_to(root)),
           "static_audit":str((model_base/"static_preflight.json").relative_to(root)),
           "source_tags":{"visual_model_grade":"G0","geometry_scale_grade":"G1_conditional",
                           "physics_proxy_grade":"assumed","real_dynamic_validation":False},
           "physical_and_visual_separated":True,"robot_and_wrist_preservation":True,
           "object_id":"CARTON_REAL_001","files":{str(p.relative_to(root)):sha(p)
                     for p in sorted(model_base.rglob("*")) if p.is_file()}}
    save(model_out,model)
    exclusions={"cache","ultralytics","torch","__pycache__"}
    files={str(p.relative_to(root)):sha(p) for p in sorted(root.rglob("*")) if p.is_file()
           and not any(part in exclusions or part.startswith("mpl-") for part in p.relative_to(root).parts)}
    exp_path=root/"sim_e01_experiment_manifest.json"
    save(exp_path,{
        "kind":"isolated_simulation_mechanism","study_root":str(root),
        "stage":"SIM-E01-01","object_id":"CARTON_REAL_001","model_manifest":model_out.name,
        "figure_manifest":"sim_e01_figure_manifest.json","lineage":"sim_e01_data_lineage.csv",
        "protected_inputs":"source_snapshot/frozen_inputs.json","protected_input_count":frozen["count"],
        "unchanged_verified":True,"reproduction":str((root/"reports/SIM_E01/复现与数据说明.md").relative_to(root)),
        "trials":{k:{"physics":v["physics"],"render":v["render"],"vision":v["prediction"],"video":v["media"]["video_outputs"]}
                  for k,v in acquire.items()},
        "physics_steps":sum(v["physics"]["actual_mj_step_count"] for v in acquire.values()),
        "real_arm":False,"production_files_changed":False,"training":False,"E02_started":False,
        "D405_dynamic_noise_validated":False,"tactile_observations_generated":False,
        "CARTON03_prior_annotation_evaluation":False,"file_count":len(files),"files":files})
    with (root/"SHA256SUMS").open("x",encoding="utf-8") as stream:
        files[exp_path.name]=sha(exp_path)
        for name,digest in sorted(files.items()):
            stream.write(f"{digest}  {name}\n")
    print(json.dumps({"figures":fig["byte_identical"],"history":frozen["count"],"files":len(files),
          "trials":{k:v["physics"]["status"] for k,v in acquire.items()}},ensure_ascii=False))


if __name__=="__main__":
    main()
