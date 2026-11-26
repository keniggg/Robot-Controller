# SIM-VT-STATE-BRIDGE-02 同状态原生 FCL 结果

**SAME_STATE_NATIVE_FCL = BLOCKED；实际 FCL 调用数 0。** 当前冻结 MuJoCo 在 Link6 上启用实测相机安装版本的 Grasp_base 碰撞网格，原 MoveIt 保留名义安装网格；两个 STL 的三角面内容不同。按本轮约束，只读 URDF 仅能移除 mimic，不允许替换或删除网格，因此不能把只读模型接到同态 FCL。现有静态程序直接封闭碰撞入口，不借用旧回执。

| 项目 | 本轮证据 |
|---|---|
| 固定基座与有限工作台 | 按静态几何和真实 carton 位姿复核，另存未授权候选场景 |
| 活动承托 | SETTLE-03 有 4 个 MuJoCo 支撑约束；这是历史仿真证据，与 FCL 碰撞或净距无关 |
| Link1–Link8、夹指—台面、机器人—carton、自碰撞 | 未调用原生 FCL；这些碰撞对没有新的判定 |
| 碰撞对、接触位置、距离 | 本轮均无 FCL 结果。不能把空值写成无碰撞或正净距；没有扩大 ACM |

唯一可能新增的安装允许对仍是 base_link ↔ observed_support；这份场景候选没有应用任何允许对。旧契约已过期，且包含不同的名义 carton 位姿。不能用旧 FIXTURE-02 的通过回执或 r1583 空世界结果替代。

证据：[本轮状态与调用计数](../evaluation/acceptance.json)、[当前场景候选](../audit/current_fixture_candidate.json)、[实测相机安装来源](../evidence/geometry_source/measured_camera_audit.json)。
