# SIM-VT-CARTON-BIND-01 RGB-D 与抽象触觉记录核查

**E · RGBD_TACTILE_CAPTURE · PARTIAL。F · ONLINE_DELIVERY_READINESS · BLOCKED。** 原 worker 的 `audit-only` 初始化曝光在物理步 0 取得。保存原始 RGB PNG、浮点轴向深度、相机内参和世界光学位姿，以及原传感器包。画幅为 653×489，原深度有效率 1.000。原名义光学验收通过，最大投影误差 0.276 mm，原阈值 1 mm。近光心相交的透明光学板由原名义光学模型识别，真实手眼未重新校准。目标位于画幅内，图中的虚线框只用于离线说明。 [初始化图像](../figures/CARTON_BIND_01_initial_rgbd.png) · [原生曝光日志](../models/worker_preflight_03/rgbd/frames.jsonl) · [光学检查](../models/worker_preflight_03/camera_projection_check.json)

按当前允许的相机设置启用 carton 侧面和皮肤，保持碰撞模型不变。冻结 YOLO CPU 原调用链对该曝光执行 **1 次离线启动诊断**，0 个通过原置信度和 NMS 的框，0 个可交给包装器的掩码。未形成合法检测锚点，预测域深度支持比例不可计算。单张初始化曝光也不足以启动 V1/V2、形成 Q1 时序或衡量恢复。推理墙钟约 418 ms 属于独立离线调用。实际采样和保存的原 worker 单调时间只覆盖这一次曝光。 [冻结预测回执](../results/static_vision/static_vision.json) · [图表来源](../figures/figure_manifest.json)

没有新的正步长轨迹、指端接触样本、抽象触觉采样或决策引用。零步进接触四点均为目标与支撑面。触觉离线路径可在守卫通过的封存轨迹上复用 GRIP-01 和 E02-A 生成器，本轮未在新场景产生样本。视觉和触觉的真实发布、估计器接收与取用时延均无实测，而且未将离线模型调用时间填入在线字段。 [触觉回放适配器](../source/derive_offline_abstract_tactile.py)
