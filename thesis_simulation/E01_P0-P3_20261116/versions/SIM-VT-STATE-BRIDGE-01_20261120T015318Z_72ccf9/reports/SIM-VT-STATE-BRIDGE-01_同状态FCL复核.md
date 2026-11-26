# SIM-VT-STATE-BRIDGE-01 同状态 FCL 复核

**MOVEIT_START_STATE = BLOCKED；NATIVE_FCL = BLOCKED。** 本轮从同一封存末态重新恢复后，按关节名生成第 128 步完整六轴和双指的候选映射，保留实际 carton 刚体位姿。独立检查仅形成如实的候选输入记录，未创建可被原 MoveIt 接收的 RobotState，未调用实际 FCL。

- 右指实际 `0.02500044422391421 m`，严格超过原入口右变量 `0.025 m`。前版保存的真实原生回执 `50mm aperture exceeded` 来自这一检查，早于起点碰撞判断。本轮不重复相同原生调用。
- 左指实际 `−0.02499954624715729 m`。原入口仅设置 `right_finger`，URDF 严格 mimic 会生成 `−0.02500044422391421 m`，与实际左指相差约 `0.897977 μm`。因而即使忽略右侧请求拒绝，仅单侧投影也不能保留原态；本轮未构造该投影为有效输入。
- 已恢复的 carton 几何中心 z=5.8857711195 mm，有限工作台、固定安装对象和模型身份均与来源核对。归档 FIXTURE-02 校验固定场景的 16 项物体变换，旧名义 carton 中心 z=6.250000 mm；另有契约到期限制。本轮使用历史契约只为恢复来源核验，没有提交旧令牌。没有扩大允许碰撞矩阵。
- 工作台正常承托由 **MuJoCo** 的 4 个活动接触约束证实。没有新的 FCL RobotState、PlanningScene、ACM 检查输出、机器人碰撞对、接触点或距离，不能把这些缺项解释为零碰撞。后续须保留唯一新增安装允许对 `base_link ↔ observed_support`，并按真实起点独立复核 Link1/2 和其他连杆、夹指、目标及自碰撞，不使用承托力替代 FCL。

直接证据：[零积分读回](../runs/restore_v3/restore_identity.json)、[状态映射回执](../evaluation/bilateral_mapping_receipt.json)、[本轮准入记录](../evaluation/native_admission.json)、[SETTLE-03 原生拒绝及实际提交内容](../evidence/parent/native_rejection.json)、[原生原始查询日志](../evidence/parent/native_queries.jsonl)。
