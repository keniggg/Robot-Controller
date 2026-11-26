# SIM-VT-SUPPORT-01 最小语义修正与回归测试

**P2 选择 D，保留阻断。** 源模型、基座网格、冻结初态、支撑姿态和坐标方向均已对上，未发现可采取 A 的场景转换错误。支撑追溯到原早期箱体合成基准，从 A 的光学对照继承了供目标承托的 (z=0) 无限平面。SRDF 固定基座并记录机器人相邻配对。现有来源没有将该无限平面定义为基座的工程安装面，B 的对象级安装接触证明未成立。冻结 STL 直接编码了负的底层坐标。C 所需的独立无穿透几何基准、可审查导出误差预算和适用域也未建立。 [合成支撑来源与 r1583 对账](../results/historical_support_identity.json) · [原 STL 几何数值](../results/support_geometry.json)

本轮改动仅在研究版 `source/moveit_scene_probe_diagnostic.cpp` 导出接触坐标、法向、变换和 FCL 形状类型。原 `scene.checkCollision` 及其请求、碰撞标志、接触对和接触深度保留，实际运行与原可执行文件逐项对账。运行入口、原 ACM、碰撞阈值、carton 模型和场景均未更改。没有任何碰撞对因诊断补丁改变判定。 [诊断差分](../source/moveit_scene_probe_diagnostic.patch) · [原字段一致性](../plans/contact_detail_replay/contact_coordinates_receipt.json)

P3 的修正后回归没有进入。机械臂/夹指穿桌、自碰、关节越限、50 mm 开口边界、模型替换和安装对象移动均列为未来修正获证后的未执行反例。本轮两个实际原生静态检查留存原判定。后续只有独立安装界面或精确几何与可复查误差预算到位，才有依据评估场景绑定的局部修正，并对上述反例重新核验。没有生成通用 ACM override 或数值放宽。 [停止记录](../audit/decision_log.jsonl)
