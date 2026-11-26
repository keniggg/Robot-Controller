# SIM-VT-SUPPORT-01 原生规划准入

**NATIVE_FCL_START_VALIDITY = BLOCKED。NATIVE_PLANNING_GUARDS = BLOCKED。** 原 source1562/r217 的 `Core::query` 使用 `scene.checkCollision()`，在不变的 URDF/SRDF、对象位姿、开口和支撑平面下复现 `start_valid=false`、`valid=false`。原 r7b 探针另实测关节限位通过且碰撞为真。诊断场景消息确认原请求的对象实际进入 `base_link` 规划场景。变换、ACM、实际请求与原始返回均保留。原隔离执行正常完成查询与归档，碰撞拒绝仍是原生判断。 [原生回执与请求](../plans/original_native_replay/exact_replay.json) · [反序列化规划场景](../plans/original_native_replay/planning_scene_and_acm.json)

r1583 的原 30 项物理验收保留。其物理场景有相同 (z=0) 支撑面和相同基座 STL。逐条解析历史 9,151 个 native 查询，所有 `objects` 均为空，包含 9,001 个 check 和 13 个 plan。另有一个已保存的视觉估计支撑面流向 MuJoCo twin，其法向约为 (0.000690,−0.000439,0.999999666)，偏置约 −0.06238 mm。该请求属于独立预测分支。因此历史结果未证明把本轮显式支撑平面及 carton 一并送入 FCL 时能够通过。

本轮未签发规划或执行许可。没有合格的原生运动轨迹、连续路径回执、闭合阶段或新检查点。 [历史查询与场景来源复核](../results/historical_support_identity.json)
