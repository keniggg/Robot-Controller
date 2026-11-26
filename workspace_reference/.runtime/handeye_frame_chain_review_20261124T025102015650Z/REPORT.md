# 相机 → 手眼 → FK 帧与版本核对（只读离线）

结论：在已封存的 Gen5 故障链与本次固定板快照中，没有发现重复外参、camera_link/optical 或 tool0/TCP 混用的可证实代码缺陷。软件变换链自洽不等于物理坐标链准确，不能由此证明机械结构正常或损坏。

## 本次实际复算

仅取历史 c01/c35 和本次已结束的 wriststart、s01–s12；排除了后续仍由主代理监督的活动步骤。s01_j3 原记录状态 failed、画幅下界 16.566 px，被保留为失败并未计为运动成功。其余目录共 56 份已存几何快照：

- 所存 tool0→camera_link 与配对手眼 YAML 最大矩阵差 2.498e−16。
- 依原 URDF 用所存实测角重算 base_link→tool0，与所存 TF 最大平移差 4.823e−13 mm、转角差 5.834e−14°。
- 保存的基座板矩阵逐项等于 A·X·B，最大差 0。
- 56 份相机内参全部与 c01 相同；均为 camera_link，整流没有改变物理相机轴。逐帧路径、整数时间戳及原件 SHA256 在 results.json。
- 原 Gen5 归档涉及的机械链 Python/C++/hpp、URDF、手眼 YAML 逐项哈希仍匹配。没有重跑原包的 724 条 SDK/703 条 TF 审计；本轮引用其已存数值并复核该摘要和所引用源码身份，区分历史结果与此次 56 份新复算。

## 调用位置与几何语义

工作树 W=/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade。

| 环节 | 可核对的位置 | 本次判定 |
|---|---|---|
| 实际模型覆盖 | W/.runtime/full_startup_candidate/candidate_pair_and_simulation.launch:2–3；candidate_parameters.launch:3–4；本轮 startup_observation.json、launch_sources.json | 正式启动包含 expanded_metric URDF 和其配对 X。单看 config/handeye.yaml 的旧值会误判；本轮快照矩阵与实际配对 X 一致。文件内历史“staged only”注释不是运行身份依据。 |
| 手眼方向 | W/src/alicia_flexible_grasp_supervisor/scripts/handeye_transform_node.py:18–41,47–55,65–70 | calibration_file 的 transformation 覆盖 xyz/q；parent=tool0、child=camera_link，发布一次静态变换，不把 X 再乘两遍。 |
| 光学轴 → ROS 相机轴 | W/src/real-arm/alicia_d_calibration/scripts/charuco_tracker.py:1061–1076 | 对 PnP 的 R、t 左乘一次 [[0,0,1],[-1,0,0],[0,-1,0]]，即 [z,−x,−y]。 |
| 深度 → camera_link | W/src/alicia_grasp_modes/src/alicia_grasp_modes/tabletop.py:59–74 | 使用同一 [z,−x,−y]；纯数学正反投影与 ChArUco 约定一致。该检查不能代替实际光学精度验证。 |
| 故障支持平面 | W/src/alicia_grasp_modes/scripts/unknown_tabletop_perception.py:3987–4017,4052–4055；tabletop.py:427–442,187–219 | exact RGB stamp 查询 base←camera；相机平面经 inverse-transpose 一次变到 base，然后按固定足印测距离。不经过指腹/TCP 偏移。 |
| 固定板诊断 | W/.runtime/bounded_joint_response_diagnostic.py:350–385；本次独立 wider_board_step.py:33–61 | A=base←tool0，X=tool0←camera_link，B=camera_link←board；Y=A X B；新运行另核对实际模型和冻结配对 X。 |
| 工具原点 | expanded_metric URDF:430–441,581–593 | Link6→Grasp_base 为单位；Grasp_base→tool0=(-0.2,−0.3,+131.18) mm，在 FK 中一次计入。X 是相对于 tool0 的，不能再当 Link6→camera 用。 |
| 接触点 | W/src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/grasp/gripper_geometry.py:30–40,1026 等；Gen5 arm/supplement.json | 指腹参考中心相对 tool0=(0.4,0.3,−30.2) mm，是后续接触几何。Gen5 原方案为 far_field_observation，contact_geometry_checked=false；指面几何不会解释此前的支持面拒绝。 |

URDF SHA256：7812d6b69e854ed9f37b4e3cbd813ecd53dab3504065b2d04d287abc6fd852e0。
配对手眼 SHA256：637701accca5eb5042075c213c5e00e9b189d3cd7788d916c8c06bf89f7b1a0c。
完整源身份和复算见 results.json、audit.py，未改上述原件。

## 深度替换对照能说明什么

主代理提供的同曝光 c01→c35 复算，RGB PnP 基座板中心漂移 12.347 mm；保持同一射线，只用同帧深度平面交点替换中心距离后为 12.191 mm。两种位移向量相差 0.711 mm。该结果未因替换距离而消除主要跨视角漂移，因此“仅是中心深度距离误差”不是这些样本的充分解释。

这是相同模型与固定板假设下的对照，深度平面不是独立真值；两条路径仍共享内参、手眼与 FK，也保留 PnP 的方向信息。不能据此彻底排除相机光学误差、板平整度/微动或深度系统误差。原临时 JSON 的原字节副本和 SHA256 已另存，不宣称本代理重跑了其图像计算。

## 仍无法证实

1. 软件链一致尚不能区分真实关节零位/轴几何/连杆尺寸、编码器后级间隙、姿态相关弹性和相机支架受力。
2. 本次矩阵复算没有重新读取原始像素或判定 PnP 歧义；原质量数值低于像素门限也不等于不存在系统偏差。
3. 已存快照采用主机读取完成时间；相机曝光时钟未标定。静止段能限制运动同步影响，不能把时钟链认定为实机同步真值。
4. 本轮没有全面重新检查所有运行分支；结论限于列出的故障感知链、固定板诊断与冻结版本，不声称整个项目不存在 bug。

当前最直接有用的排除是：不是源文件名字相同但在这些快照里用了不同的 X/URDF，也不是在这条已核查支持面链中明显重复乘外参或多加工具偏移。要继续分辨根因，保留当前参数，用新一批固定板多姿态实测先比较与 X 无关的相对旋转角不变量，再看留出姿态与外部抓取几何；不能用训练残差下降代替修复通过。
