"""Summarize numerical FK evidence as a standalone Chinese protocol report."""
import json
from pathlib import Path
R=Path(__file__).resolve().parents[1]
read=lambda fn:json.loads((R/fn).read_text())
local=read("results/geometric_local.json")
s=read("results/geometric_source_evidence.json")
ext=read("results/geometric_refined_summary.json")
js=read("results/geometric_joint_summary.json")
nearest=read("results/geometric_joint_nearest.json") if (R/"results/geometric_joint_nearest.json").exists() else None
sel=read("plans/geometric_selected_pair.json") if (R/"plans/geometric_selected_pair.json").exists() else None
a=local["A"]
rows=[]
for title,rec in zip(["沿相机像平面竖直平移","保持中心欧氏距离并沿球面平移","固定光心并改变俯仰"],local["variants"]):
    c=rec["match"];b=rec["B"]
    rows.append(f'| {title} | {100*b["fov_ratio"]:.2f}% | {c["range_delta_mm"]:.3f} | {c["axial_delta_mm"]:.3f} | {c["target_view_deg"]:.3f} | {c["orientation_deg"]:.3f} | {c["equivalent_linear_scale_ratio"]:.4f} | {c["delta_center_v_px"]:.1f} |')
if nearest:
    bn=nearest["closest_actual_FK_B"];cn=nearest["actual_FK_match"]
    nearest_line=f'最接近的无碰撞 A 所配理想 B 入画率为 {nearest["ideal_B"]["fov_ratio"]:.4%}，邻域 IK 后真实 FK B 为 {bn["fov_ratio"]:.4%}。完整姿态、各项检查及静态接触见 `results/geometric_joint_nearest.json`。'
else:
    nearest_line="这一关节搜索中未取得可记录的近邻 B。"
if sel:
    aa,bb,cc=sel["A"],sel["B"],sel["match"]
    result=f'找到一对原模型静态 FK 配对，A/B 入画率为 {aa["fov_ratio"]:.4%}/{bb["fov_ratio"]:.4%}，光心至 carton 距离分别为 {aa["range_m"]*1000:.2f}/{bb["range_m"]*1000:.2f} mm，目标坐标系视向差 {cc["target_view_deg"]:.3f}°、相机旋转 {cc["orientation_deg"]:.3f}°。正式路径与动态许可须另查原生守卫回执。'
else:
    result="有限的原模型关节搜索未得到同时通过入画、匹配与静态接触筛查的配对。"
report=f"""# SIM-VT-OBSPOSE-01 观察构型冻结协议与几何复核

**局部近接触构型。** 从 f1391 源步 46495 仅读取六个实际关节角，在新建 MjData 中按名义目标和 50 mm 指令开口重算。A 目标中心光学坐标为 (16.211, 83.426, 102.769) mm，欧氏距离 133.358 mm。冻结原投影器得到完整框 {a['width_px']:.2f} × {a['height_px']:.2f} px，底边裁切后留下 {a['fov_ratio']:.4%}；历史实际 f1391 留下 22.1053%。名义目标中心高 6.250 mm，历史值为 5.882 mm。该静态设计无已沉降支撑资格。

**配对口径。** 同一腕部相机、carton、工作台、照明、几何身份。A 仅越过底边，入画面积比在 20–24%。此区间由本轮研究设计事先选为围绕历史约 22% 的 ±2 个百分点复现窗，缺少将 24% 解释为检测或物理安全阈值的依据；B 至少 90%。在取得任何新图像前登记 `configs/geometric_match_protocol.json`。配对欧氏距离差和光轴中心深度差均 ≤3 mm，目标固定坐标系至光心的单位向量夹角 ≤1°、相机完整相对旋转测地角 ≤1°。相机光学坐标中的目标中心视线可随试验操纵量变化，单独记录。B 相对 A 的姿态以旋转向量报告，避免欧拉角分支。面积等效线性尺度测量 √完整投影面积，以 3 mm 深度预算及 1 个等效像素预算约束其对数比，同时存实际包络宽高；横向图像漂移限 1+fx·0.003/min(zA,zB) px。容差是本实验的设计选择，实物独立置信界与运动许可另需证据。

**依据。** 实际外参来自与扩域 URDF 配套的 20260929 手眼文件（SHA-256 637701ac…）。冻结模型的夹掌—OpenGL 相机变换与原测量安装审计逐元素最大差 {s['same_palm_mount_max_abs']:.3g}。扩域 8 组相对固定参考位置 RMS/最大 0.592/0.823 mm，转角 0.140/0.257°；72 组 J2/J3 同会话板中心最大两两漂移 2.168 mm。9 月 27 日原标定的参数矩阵不同，原验收 RMS/最大上限 3/5 mm、1/2°；本研究选用其中较严的 RMS 数值作为**单对**诊断上限，没有双端叠加。原原生规划关节空间终端数值容许量 1e−9，历史 C01 轨迹末点相对给定六轴目标的最大差 {s['native_planned_arm_end_residual_rad']:.1e} rad。历史 N1 最大实际追随差为 0.0114501 rad，因此正式曝光还必须逐次核对真实姿态。冻结模拟分辨率 653×489，K=(395.768291,395.602756,324.996124,250.833984)，0.0193611–96.8055 m 裁剪。仅对冻结箱体 8 顶点与印刷面 4 顶点计算完整凸投影，再与像幅求交；该量不计机械遮挡。当前仿真没有实测纹理照度或实物代理毫米级外形误差标定。

| 固定 A 到 90% 的设计（原模型真实 FK） | B 入画率 | 欧氏差 mm | 光轴差 mm | 目标系视向差 ° | 相机旋转 ° | 等效尺度 B/A | 垂直中心变化 px |
|---|---:|---:|---:|---:|---:|---:|---:|
{chr(10).join(rows)}

纯像平面平移需要 57.642 mm。局部结果在 `results/geometric_local.json`，完整连续 B 的保守上界见 `results/proposal_A_bound.json`。该解域仅固定这个近接触 A。改变绝对观察距离和 carton 投影方向有机会产生另一组几何结果。

**双端联合设计。** 初始 2,592 个光心/朝向组合使用三组角度及半径偏移。随后保持上一段容差，用 `configs/geometric_extended_search.json` 的 0.16–0.56 m、8 个仰角、15° 方位步长及两个滚转方向求解两端。逐个理想 A 使目标位于 22.1% 或 23.9%，对 B 先求径向/轴向约束交集，再分配相机旋转与目标系视向预算。{ext['evaluated_A']:,} 个有效 A、{ext['tested_optical_pairs']:,} 次投影比较，对 {ext['passed_grid_A']:,} 个理想 A 能得到合格光学 B。按离原始腕姿代价排名，前 {ext['ik_A_attempts']} 个受限 IK 的 A 均未达到 0.01 mm/0.005° 数值逼近精度。在该排序与两组初值中，合并残差最小的候选仍相差 3.013 mm、5.510°；这是一类 IK 构造未成功的记录，未排除其他逆解。

**从真实 FK 直接搜索。** 按 `configs/geometric_joint_space_search.json` 固定种子 20261122，在六轴限位内检验 {js['max_draws']:,} 组，光学初筛留下 {js.get('optical_prefilter_pass',0):,} 组。以可能的入画位移与目标高度排序，实际取 {js.get('root_seeds',0)} 组，经 J5/J6/J4 一维求根得到 {js.get('solved_A',0)} 次不重复 A；{js.get('static_clear_A',0)} 次同时满足仅底边裁切和静态无额外碰撞。B 在 A 附近求原模型 IK。{result} {nearest_line}

**真实沉降后的同构型重验。** 原模型独立沉降至步 128 后，目标中心高从 6.250 mm 变至 5.885771 mm。冻结 A 的完整投影高度约 28.13 px；中心向图像上方移动 0.7144 px，图内相交面积由 733.87 增至 825.63 px²。A 入画变为 **24.92781%**，超出冻结 24.00% 上界 0.92781 个百分点。B 为 97.61049%。相同两个腕姿的欧氏距离差 2.99266 mm、轴向差 2.45254 mm、完整旋转 0.99800°、目标系视向差 0.99874°、等效尺度比 0.996274 均通过。此次重算仅把冻结六轴参考放到真实沉降的 target/finger 状态。完整八项几何检查中，A 窗为唯一未过项。冻结两端的六轴指令无需改写即可复核。历史 f1391 的实际欧氏距离 133.649 mm，此新 A 按真实沉降目标重算为 283.847 mm，比原曝光多 150.198 mm；宽域配对内的距离匹配不能证明复现原接触期的绝对尺度。正式观察在该几何门停止，正式曝光为 0。原始结果为 `results/geometric_settled_readback.json`，`source_snapshot/geometric_settled.py` 支持原样复核。

**复算和边界。** 在同一机运行 `/usr/bin/python3 -s -B source_snapshot/geometric_pair.py`、`geometric_refined.py`、`geometric_joint_space.py`、`geometric_provenance.py`，各脚本均使用同一目录。源文件、SHA-256、原规划回执、相机矩阵及名义 A 的 12 个光学顶点在 `results/geometric_source_evidence.json`。所有本报告计算均为几何设计，积分、渲染、推理为 0。区域裁切之外的物理视向、背景像素及投影尺度如何影响检测，只能由实际获准的新曝光比较。
"""
(R/"reports/观察构型冻结协议.md").write_text(report)
