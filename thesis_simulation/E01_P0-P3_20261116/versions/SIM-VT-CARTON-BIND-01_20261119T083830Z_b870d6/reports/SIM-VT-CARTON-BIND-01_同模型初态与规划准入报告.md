# SIM-VT-CARTON-BIND-01 同模型初态与规划准入

**B · CARTON_INITIAL_STATE · PASS，限原 worker 的物理初态。C · NATIVE_PLANNING_AND_GUARDS · BLOCKED。** 本轮只为固定场景静止观察核验。静止参考是同一个关节向量。场景真值仅供私有模型装配、初态/碰撞核查和离线评价。 [物理初态回执](../models/worker_preflight_03/research_carton_initial.json) · [原生 FCL 回执](../plans/native_fcl_01/stationary_native_plan.json)

| 检查 | 实际结果 |
|---|---|
| 初态来源 | 从 E02-B `view_contact_01` 的已封存初始状态提取候选关节、位姿和开口，经新模型和原 worker reset 重验，控制和关节限位通过，速度为零。未复用旧轨迹或动态检查点 |
| 夹爪 | 命令 50 mm，原全指碰撞网格投影开口 49.999494 mm。静止阶段没有闭合请求。25.71 mm 代理短边不给予夹持许可 |
| MuJoCo 初态接触 | 原 `trajectory_component.motion_contact_failure` 未触发。仅四个 `detected_support`–`diagnostic_target` 接触点，签名距离 0 m。没有初态机器人/目标、自碰撞或机器人/环境接触 |
| 独立零步进核验 | 在装配产物上执行 `mj_forward`，四点接触和无违规一致。目标八角投影边界约 [274.34,199.67,408.98,290.43] px，画幅 653×489。投影边界是离线几何证据 |
| 原生 MoveIt/FCL | 原 r217 NativeMoveIt，原 URDF/SRDF 与原参数，查询同一个关节向量、真实代理位姿和 (z=0) 支撑平面。`start_valid=false`，`valid=false`。保留原拒绝，未生成原生运动轨迹或许可 |
| 拒绝定位 | 用已封存 r7b FCL 接触探针在同一 URDF、SRDF、关节、开口、目标盒和支撑平面上复查。关节范围通过。唯一报出的几何对为 `base_link–observed_support`，五个 FCL 接触点的数值深度均为 (1.490116086	imes10^{-10}) m。探针用于定位碰撞对，以 r217 拒绝控制准入 |

原生拒绝路径位于 `moveit_native_core.cpp` 的 `Core::query`、`valid` 调用 `scene.checkCollision`（约 85–97、113 行）。本轮保留原 ACM，未移走支撑面、调整模型或改变碰撞容差。独立探针观测到的近零深度只量化实际 FCL 结果。原 MuJoCo 世界基座与原 FCL `base_link` 对该平面的边界判断有差异，尚无经原守卫接受的新场景语义证据。后续需明确基座与支撑面各自的可碰撞几何来源，在同一真实场景中重新获得两套一致的守卫回执。完整的观察运动、接近和闭合仍需各自合法轨迹与阶段证明。 [FCL 接触对原始输出](../plans/fcl_pair_diagnostic/moveit_contact_pairs.json) · [独立初态数值](../results/initial_independent_check.json)
