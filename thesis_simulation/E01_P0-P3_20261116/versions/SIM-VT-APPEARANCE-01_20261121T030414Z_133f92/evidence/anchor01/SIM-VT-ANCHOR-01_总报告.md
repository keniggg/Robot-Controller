# SIM-VT-ANCHOR-01 历史阳性观察构型迁移验收

**历史检测阳性复现通过。3 个当前场景候选均未取得合格视觉锚点，流程停在 P2。** 新轨迹规划和物理先导未启动，本轮新增 MuJoCo 积分 **0 步**、控制参考写入 **0 次**、正式曝光 **0 帧**。

## 固定五帧对照

E02-B 的 `view_a_01` 第 0 帧和 `view_contact_01` 第 95 帧由当前冻结入口重现，检测分数分别为 0.82088685 和 0.84163946，框和实例掩码与历史一致，预测域有效深度比例均为 1.0。PILOT-02 正式曝光 000000、000012、000024 继续返回 `no_detection`。五次调用均使用来源锁定的裸 RGB、同一冻结权重与全图预处理，历史未记录的张量字段保持为空。原始数据、实际预处理和逐帧回执见 `evidence/p1_inputs/` 与 `raw/p1/`。

## 当前场景的三候选筛查

从历史的相机世界位姿和目标世界位姿得到 `O_T_C = inverse(W_T_O_history) × W_T_C_history`，再用当前 carton 位姿计算 `W_T_C_goal = W_T_O_current × O_T_C`。通过冻结测量安装关系反解末端目标。每个实际候选使用原生 IK、静态 MoveIt/FCL 与独立 MuJoCo 状态副本核验腕部视角。相机光学轴、场景和模型资产的来源记录在 `configs/candidate_sources.json` 和原生回执。

| 候选 | 历史来源 | 历史仿真时间 s | 历史分数 | 原生几何 | 相机位置残差 μm | 机器人–环境最小净距 mm | 可见 / 投影像素 | 当前冻结检测 |
| --- | --- | ---: | ---: | --- | ---: | ---: | ---: | --- |
| candidate_01 | `view_a_01` #0 | 0.000 | 0.820887 | CANDIDATE_GEOMETRY_PASS | 0.002 | 79.978 | 5,836/5,861 | `no_detection` |
| candidate_02 | `view_contact_01` #95 | 6.000 | 0.841639 | CANDIDATE_GEOMETRY_PASS | 1.385 | 42.634 | 11,073/11,076 | `no_detection` |
| candidate_03 | `view_a_01` #47 | 2.800 | 0.805957 | CANDIDATE_GEOMETRY_PASS | 0.421 | 77.323 | 5,908/5,933 | `no_detection` |

独立后评估重建了 3 张候选的可见目标监督，核对原始 RGB 和深度一致。所有有预览的候选均未返回可用预测掩码，预测域深度及掩码 IoU 记为不可计算。第二候选在画幅底边受裁切。表内投影像素只统计图像内投影，分数接近 1 不表示完整目标均在画幅内。当前有限工作台使用原冻结灰色渲染，历史阳性记录使用黑色支撑外观。两种条件的外观确有差异，本轮证据无法单独归因于背景。

第一候选的原始视觉记录带有继承的 RUN 标志，实际是在独立诊断状态下零积分采集。保留原件并记录阶段标注纠正，第二、第三候选的采集入口显式标为静态预览。修正只影响阶段标签，冻结推理、原始图像和候选判定均按原件对账。见 `audit/p2_static_preview_label_correction.json`。第三候选首次启动因只读脚本的冻结导入清单缺项而提前停止，当时尚未调用原生 IK 或 FCL。归档原回执并补齐同一数据来源的 SHA-256 后，第三候选的正式静态几何检查通过。

## 运行及质量证据

P2 要求几何检查通过、当前场景冻结检测达到接收条件，且预测掩码与事后可见目标匹配。有限清单已用完，未触发 P3。没有本轮实际到位、运行锚点、锚点后相机运动、有效 tracker_update 或在线 Q1 状态，因此检测/非检测正式帧的交付分组耗时也无样本。P2 的候选预览和监督渲染各有单独回执。

| 验收项 | 结论 |
| --- | --- |
| `HISTORICAL_POSITIVE_REPRODUCTION` | `PASS` |
| `CURRENT_SCENE_CANDIDATE` | `BLOCKED_NO_QUALIFIED_CANDIDATE` |
| `NATIVE_NEW_OBSERVATION_PLAN` | `NOT_RUN` |
| `PHYSICAL_NONCONTACT_EXECUTION` | `NOT_RUN` |
| `FRESH_RUNTIME_ANCHOR` | `NOT_RUN` |
| `ONLINE_TRACKING_AFTER_ANCHOR` | `NOT_EVALUABLE` |
| `OFFLINE_VISIBLE_MASK_EVALUATION` | `PARTIAL_STATIC_ONLY` |
| `Q1_DEVELOPMENT_EVALUATION` | `NOT_EVALUABLE` |
| `ONLINE_OFFLINE_RECONCILIATION` | `NOT_RUN` |

PILOT-02 的 859 步物理执行和 26 帧在线交付通过证据保留。本轮未连接硬件，T1–T6 新增独立源组为 0，正式 M0–M6 维持 HOLD。已补齐阶段记录、两组可追溯 PNG/PDF/CSV 以及 Windows 交接。
