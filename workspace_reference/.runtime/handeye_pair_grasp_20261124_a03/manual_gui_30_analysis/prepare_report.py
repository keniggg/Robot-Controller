from pathlib import Path
import csv, hashlib, json
import numpy as np

P=Path(__file__).resolve().parent
d=json.loads((P/'RESULTS_GUI_ENV.json').read_bytes())
a=json.loads((P/'input_audit_verified.json').read_bytes())
v=json.loads((P/'verification.json').read_bytes())
r=d['methods']['Tsai-Lenz']
worst=sorted((row for f in r['folds'] for row in f['new']['rows']),key=lambda x:x['center_mm'],reverse=True)[0]
table=[]
for key,title,unit in [('center_mm','板心到训练参考的距离','mm'),('rotation_deg','板方向到训练参考的转角','deg'),('nine_point_max_normal_mm','板上九点最大法向差','mm')]:
 old=r['cross_validation']['old'][key];new=r['cross_validation']['new'][key]
 table.append(f"|{title} / {unit}|{old['p50']:.3f}|{old['p95']:.3f}|{old['maximum']:.3f}|{new['p50']:.3f}|{new['p95']:.3f}|{new['maximum']:.3f}|")
comparison='\n'.join(table)
xyz=np.array(r['full_translation_mm'])
quat=r['full_quaternion_xyzw']
text=f"""# 手动 30 组手眼标定核验

现用运动学固定为 SHA256 `{a['baseline']['robot_description_sha256']}`，现用手眼为 `{a['baseline']['handeye_file_sha256']}`。上位机的 30 组服务回读与 samples_0030.json 逐项一致。

数据可用于手眼求解。新手眼在这批数据的留出验证中改善了几何一致性，但仍有厘米量级的最差留出残差，完整补视任务所需的空间精度还需验证。当前结果作为待审候选保存。

## 样本质量和姿态覆盖

30/30 组具有匹配的在线角点质量记录、相邻原始 TF 时间戳和 SDK 实测关节证据。全部记录达到角点不少于 35、图像边缘余量不少于 20 px、重投影 RMS 不超过 1.5 px 的核对条件。反求的采样时刻前 0.8 秒内，至少 6 条关节反馈，实际记录覆盖不少于 0.6 秒，最大间隔不超过 0.25 秒，六轴峰峰值不超过 0.15 度。逐项结果保存在 input_audit_verified.json。

最大相机相对平移 {a['camera_max_relative_translation_mm']:.3f} mm，最大相对旋转 {a['camera_max_relative_rotation_deg']:.3f} deg，两项最大值可来自不同帧对。三维相对旋转向量奇异值为 {a['relative_rotation_excitation_singular_values']}，比值 {a['relative_rotation_excitation_condition']:.3f}，该数据包含多轴旋转激励。六轴差均小于等于 1 度的近重复姿态对为 0。

本轮存档记录了变换、关节及质量摘要，原始 RGB-D 图像未由该采样存档器保留，因此无法对这 30 站逐张重检测角点。easy_handeye 服务返回时省略了变换头部。采样时刻由光学变换在相邻原始 TF 帧之间的插值反求，相关原始纳秒时间戳和残差均已保存。此处报告插值关联证据，不能将其记作原服务直接保存的采样时间戳。板在整个采集期间固定为实验假设。

## 冻结计算和新旧比较

主方法沿用上位机选中的 OpenCV/Tsai-Lenz。五折按样本原始序号取模分组，每折训练 24 组、验证 6 组，每个样本只作为验证样本一次。方案在拟合前已写入 FROZEN_PLAN.json。比较两套手眼均采用同一版运动学，各折的板参考只由该折训练集计算，验证组不参与拟合或参考构造。统计为 30 个留出误差的直接分位数，采用 NumPy 默认线性插值。

|指标|现用 p50|现用 p95|现用最大|新 p50|新 p95|新最大|
|---|---:|---:|---:|---:|---:|---:|
{comparison}

板心 p95 降幅 {(1-r['cross_validation']['new']['center_mm']['p95']/r['cross_validation']['old']['center_mm']['p95'])*100:.2f}%。
最差验证样本为第 {worst['index']} 组，板心差 {worst['center_mm']:.3f} mm，方向差 {worst['rotation_deg']:.3f} deg。其关节角位于当前 URDF 范围内。

全 30 组拟合后，板心成对最大差为 {r['full_fit_new']['pairwise_max_center_mm']:.3f} mm。这是拟合集内部描述，不作为留出精度或 TCP 绝对精度。

Tsai、Park、Horaud、Daniilidis 的留出板心 p95 分别为 {d['methods']['Tsai-Lenz']['cross_validation']['new']['center_mm']['p95']:.3f}、{d['methods']['Park']['cross_validation']['new']['center_mm']['p95']:.3f}、{d['methods']['Horaud']['cross_validation']['new']['center_mm']['p95']:.3f}、{d['methods']['Daniilidis']['cross_validation']['new']['center_mm']['p95']:.3f} mm。各算法均有约 10 mm 的最大残差，Andreff 在本轮更差，全部结果保留在 RESULTS_GUI_ENV.json。没有按验证组挑换正式算法。

## 3 组超出模型范围的含义

第 8、9 组 J1 实测为 -125.947 deg，URDF 下限 -123.759 deg。第 22 组 J5 实测 -91.406 deg，URDF 下限 -89.954 deg。
上位机源文件 joint_control_widget.py 第 451 行将各轴滑条范围设为 -3.14 至 +3.14 rad。原 alicia_duo_with_gripper.urdf、expanded_metric 候选与当前 effective78 模型对 J1 和 J5 保留同样的 limit 字段。因此手动输入范围与规划模型范围存在配置不一致，现有证据未显示本次运行加载了另一份手眼配套模型。

离线正运动学按完整实测角计算，限位越界单列，未对实测角裁剪、投影或取代。该离线计算不会生成命令。
为判断三组是否影响比较结论，预先冻结剔除 8、9、22 的敏感性分析。在剩余 27 组上沿同一折规则重新计算，板心 p95 为 {d['within_urdf_sensitivity']['cross_validation']['new']['center_mm']['p95']:.3f} mm，最差 {d['within_urdf_sensitivity']['cross_validation']['new']['center_mm']['maximum']:.3f} mm，说明这些限位差异不足以解释全部残差。限位尚未更改。

## 新手眼候选

方向为 tool0 <- camera_link。

平移 XYZ 为 ({xyz[0]:.6f}, {xyz[1]:.6f}, {xyz[2]:.6f}) mm。
四元数 XYZW 为 {quat}。
完整 4x4 矩阵及五折参数保存在 RESULTS_GUI_ENV.json，候选 YAML 为 handeye_30_candidate.yaml。
拟合仅求相机到工具的刚体变换，当前 effective78 运动学参数固定。机械结构误差、回差、标定板物理尺寸和真实 TCP 精度未由本次求解独立测定。

## 独立的前次两站诊断

前次手动大跨度两站未用于本轮拟合。应用现用参数时，板心差中位数 {v['independent_manual_pair']['existing']['p50']:.3f} mm。换用本轮候选后为 {v['independent_manual_pair']['new_gui_Tsai']['p50']:.3f} mm。该第二站当时由完全观测的 RGB 裁剪离线估姿，在线检测因扩大 ROI 触及无效区而拒绝。因此本项作为额外离线诊断记录，保留在线拒绝事实。

## 计算复核与证据边界

上位机 compute_calibration 返回 valid=true，离线采用同版本 OpenCV 4.13.0 复算，完整矩阵最大元素差 {v['gui_vs_offline_max_matrix_difference']:.3g}。
合成已知手眼变换的正反方向检查最大矩阵差 {v['synthetic_known_transform_max_matrix_difference']:.3g}。
早期系统 OpenCV 4.2 的计算另存 RESULTS.json；环境差异已核实，正式比较引用 RESULTS_GUI_ENV.json。合成夹具仅用于数值实现检查。

数据满足本次已记录的求解条件，多轴取景充分。候选的留出误差优于现用参数，剩余最大误差达到 {worst['center_mm']:.2f} mm。现有结果尚未证明新手眼足以解决大跨度补视任务。软件能返回有效解与完整抓取精度验证是两个验收步骤。

本轮实际工作为读取、计算和候选归档。发布、上机加载和实体抓取结果仍待后续验证。
"""
with (P/'REPORT.md').open('x') as f:f.write(text)
candidate=dict(parameters=dict(eye_on_hand=True,robot_base_frame='base_link',
 robot_effector_frame='tool0',tracking_base_frame='camera_link',tracking_marker_frame='charuco_board'),
 transformation=dict(zip(['x','y','z'],(xyz/1000).tolist()),**dict(zip(['qx','qy','qz','qw'],quat))))
import yaml
with (P/'handeye_30_candidate.yaml').open('x') as f:
 f.write('# Review candidate computed from 30 manual samples. Bound to the current effective78 model.\n')
 yaml.safe_dump(candidate,f,sort_keys=False)
with (P/'per_sample_validation.csv').open('x',newline='') as f:
 fields=['index','fold','old_center_mm','new_center_mm','old_rotation_deg','new_rotation_deg','old_nine_point_max_normal_mm','new_nine_point_max_normal_mm']
 w=csv.DictWriter(f,fieldnames=fields);w.writeheader()
 for i,fold in enumerate(r['folds']):
  for old,new in zip(fold['old']['rows'],fold['new']['rows']):
   w.writerow(dict(index=new['index'],fold=i,**{prefix+'_'+k:row[k] for prefix,row in [('old',old),('new',new)] for k in ['center_mm','rotation_deg','nine_point_max_normal_mm']}))
with (P/'source_hashes.json').open('x') as f:
 json.dump({str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in [
 Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_flexible_grasp_supervisor/gui/widgets/joint_control_widget.py'),
 Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/real-arm/alicia_d_descriptions/urdf/alicia_duo_with_gripper.urdf'),
 Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime/candidate_models/current_assembly_20261124_a01/current_assembly_effective78.urdf')]},f,indent=2)
print('report and candidate generated')
