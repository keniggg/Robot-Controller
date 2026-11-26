# SIM-VT-SETTLE-01 接触生成与初始化机制

**原零步进拒绝已复现。** 真实隔离 worker 使用 FIXTURE-02 的同一模型、同一垫板和有限工作台、同一机器人与 carton 初态。在原 reset 之后调用原 `research_carton_scene.check_initial`，收到 `RESEARCH_CARTON_INITIAL_TARGET_SUPPORT_MISSING`。解析同高与极小几何距离均未计入接触。 [原始拒绝](../settling/preparation/research_carton_initial.json)

| 属性 | `target_obb` | `carton_work_support_geom` |
|---|---|---|
| geom / body / weld ID | 21 / 9 / 9 | 23 / 10 / 0 |
| 刚体 | `diagnostic_target`，自由关节 | `detected_support`，固定姿态 |
| contype / conaffinity | 1 / 1 | 1 / 1 |
| margin / gap | 0 / 0 m | 0 / 0 m |
| solref | [0.02, 1.0] | [0.02, 1.0] |
| solimp | [0.9, 0.95, 0.001, 0.5, 2.0] | [0.9, 0.95, 0.001, 0.5, 2.0] |
| friction | [0.1, 0.005, 0.0001] | [1.2, 0.08, 0.02] |

这对几何的焊接组不同且接触位掩码相容。原初态门在任何正式积分前执行，要求原关节参考逐值相同、全量速度严格为零、有效限位、按目标和支撑刚体归类的已发出接触记录以及初态穿透界限。原 `require_stationary_contact` 检查存在距离不超过 1 nm 的目标—支撑记录并拒绝意外接触。它自身不要求 `efc_address` 或正向支撑力。完整 `check_initial` 还拒绝负距离超过 1 nm 的支撑接触。原正式阶段逐步检查正法向支撑力及原安全守卫。 [原模型接触参数](../settling/preparation/support_pair_before_integration.json) · [研究接口差分](../audit/a_physics_worker.patch)

零步进几何近零、进入 contact 列表、活动约束中的接触、正向承托和持续静止分别记账。预备时以精确 geom 对识别支撑，只把实际 EFC 接触约束中的向上正力记为活动承托。每步读的是该物理步完成后 `mj_forward` 的实际求解结果。旧 `PhysicalCheckpoint` 需要已经完成并验收的正式物理轮次，当前 1 s 预备范围使用单独隔离阶段。预备接口仅能在 `--audit-only --headless` 下进入，没有正式部署、动作发布或执行放行。原守卫文件逐字节保留。
