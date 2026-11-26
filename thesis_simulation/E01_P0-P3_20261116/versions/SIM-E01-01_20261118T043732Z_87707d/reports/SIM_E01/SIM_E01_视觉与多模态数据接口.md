# SIM-E01-01 视觉观测与后续时序训练接口

每个试次的复合时序入口为 `datasets/SIM_E01/annotations/<trial_id>/multimodal_frames.jsonl`。以 `trial_id`、`frame_id`、`physics_step` 及 `timestamp_sim` 协同关联相机帧、物理状态和接触，整段试次分别存档。

| 分区 | 内容与用途 |
|---|---|
| 公共帧元数据 | run_id、trial_id、frame_id、physics_step、时间戳、采样类型和仿真阶段 |
| robot_state | 机器人关节、末端、相机、夹爪开口与控制指令，使用仿真记录时间 |
| visual_observation | 当帧 RGB、轴向深度、内参和支持域、冻结预测掩码/框、检测状态、跟踪状态和龄期 |
| simulation_visual_truth | 同状态目标投影/可见掩码、物体位姿/速度、相机距离、几何可见性、预测离线评价 |
| simulation_contact_truth | MuJoCo 接触状态、左右法向力与接触位置；滑移标签保留 unknown |
| tactile_observation_placeholder | available=false，source=not_generated |

视觉适配器仅将图像 PNG 解码所得原尺寸 BGR 输入原版预测器。掩码区域的深度统计以预测掩码与显式支持域交集为分母。Q_visual 保存各项观测来源和有效性，研究所用几何可见性由单独的仿真真值区提供。后续部署模型的输入应通过 visual_observation 内字段白名单提取，阶段标签、接触力、物体仿真状态和视场比例用于监督或离线评价。观测年龄按仿真采样时钟计算，离线推理运行耗时使用墙钟另存。训练或测试划分以整试次为单位。

固定在规则相机帧上调度推理。非规则事件帧与间隔内帧若未推理，状态为 not_scheduled。每帧仅用当帧新检测更新跟踪。超过 0.5 s 或当前中心与前次观测相距超过 100 px 后的新检测开启新跟踪身份，坐标阈值沿用研究基线。跟踪保持期间当前掩码、中心、深度和置信度为空。可见面积、中心误差及掩码重合度均在结果封存后计算；中心误差比较当前预测像素质心与可见掩码质心，完整物体位姿没有独立视觉估计。

## SIM-E02 前核验触觉几何

当前协议工作区的 `src/alicia_flexible_grasp_supervisor/config/tactile.yaml` 启用左右独立地址，支持各 60 路压力值，SHA256 为 `dd007ad7229d0132495b9cb79ea44f49b621dd043686317f5f99b9d1c636176c`。目前代码中的 12×5 形状写入消息元数据并用于基于通道索引的中心代理。其物理点位映射尚需独立校验。汇报虚拟触觉前需获得通道顺序、各点局部位姿和标定信息，区分夹指坐标与阵列电子读出顺序。本次没有生成触觉数值或真实压力结论。
