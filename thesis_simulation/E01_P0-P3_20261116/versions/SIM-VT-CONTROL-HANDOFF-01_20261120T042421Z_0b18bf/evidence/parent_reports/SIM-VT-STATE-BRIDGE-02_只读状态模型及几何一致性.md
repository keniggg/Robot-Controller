# SIM-VT-STATE-BRIDGE-02 只读状态模型及几何一致性

**OBSERVED_STATE_ONLY_MODEL：PASS；FK_GEOMETRY_CROSSCHECK：BLOCKED。** 实际 MoveIt RobotState 使用 [observed_state_only.urdf](../models/research/observed_state_only.urdf)，按名称无损读回同一末态的六轴及左右实测值，机械位置范围检查通过。该模型完整保留原生 URDF 的碰撞几何和 SRDF；但是，原生碰撞几何并不完全等同于冻结 MuJoCo 的实际碰撞场景。

- **模型差异**：在已有原模型 mimic 探针证据后派生，只移除 `left_finger` 对 `right_finger` 的 multiplier −1、offset 0 的一个 mimic 标签。独立 XML 结构比较验证其余全部属性、子节点和顺序保持，包括关节名称、范围、父子关系、轴、原点、视觉与碰撞 URI。实际原生实例化的 10 组碰撞三角形逐坐标与对应原始 STL 完全一致；该比较只整理三角形和顶点的记录顺序，不舍入、不设几何容差。左指机械范围仍为 [−0.05,0] m，右指 [0,0.05] m。模型只可用于静态实测状态说明。
- **FK 来源**：MuJoCo 3.2.3 使用完整封存哈希固定的 qpos、mocap 及源仿真时钟，通过实际 `mj_kinematics` 读取世界位姿。qpos 逐字节保持、ctrl 始终保持新实例默认值、`mj_forward=0`、`mj_step=0`。MoveIt 通过实际实例读回全部八位置和世界位姿。对有内部网格质心变换的 MuJoCo 几何，显式消去编译中心/姿态，比较原 STL 局部坐标表达。Base/Link1–8 的 9 个对应碰撞 STL 源、尺度和原点定义均可追溯；MuJoCo 接触凸壳与 MoveIt 三角网引擎语义没有被视为相同。
- **双指实测对照**：Link7 与 Link8 的 FK 世界平移差分别为 **0.356480 μm**、**0.343048 μm**，角差为 **1.383746 μrad**、**0.736655 μrad**；原 STL 同编号顶点的世界最大位移为 **0.369760 μm**、**0.348288 μm**。其上游也有可见模型序列化差值。冻结 URDF 中双指 z 原点 0.131180183660255 m，而 MJCF 是 0.13118 m；两者 RPY/四元数表达也不同。用与实测完全一致的 qpos 按 URDF 原点和轴独立复算，和原生 FK 相符至浮点评估误差量级。报告差值但不把其按任意阈值视为零。
- **阻断掌部/相机碰撞层**：MuJoCo 的 `Grasp_base` 是 Link6 下 **活动碰撞 geom 15**（contype=1、conaffinity=1），引用 `Grasp_base_measured_camera.STL`（SHA-256 `07e4d4e1438f8595…`）；MoveIt 的 `Grasp_base` 是 Link6 的固接子链，使用原 `Grasp_base.STL`（`ac32d9d5aada7ef2…`）。两者均 17,564 三角形，实算 **3,804 个三角形顶点改变**，按原记录顺序最大顶点位移 **15.043 mm**（不是 Hausdorff 距离），局部 x、z 最小值分别变化 **1.063 mm**、**1.153 mm**。封存安装审计已指出修改了测量相机外形所参与的 MuJoCo 碰撞壳；原规划器继续保留原 CAD。这是实际几何差异，不由数值 FK 差值解释，亦不是只影响渲染。

根据只允许移除 mimic、保持原 URDF 碰撞网格的限制，不能以替换掌部网格、开新 ACM 匹配项或忽略活动几何来宣称同态 FCL。**本轮不调用 FCL，不构造通过状态或碰撞结果。** 后续须另行授权对两套掌部模型的同形表达做源一致性验证，并保持原命令链隔离，之后再谈同状态碰撞检查。

复核资料：[实际 MuJoCo 运动学](../runs/mujoco_kinematics/mujoco_kinematics.json)、[实测双指 MoveIt 原始输出](../runs/observed_state/native_stdout.json)、[逐链接和网格比较](../evaluation/fk_mesh_crosscheck.csv)、[网格完整数值记录](../evaluation/fk_geometry_crosscheck.json)、[已登记相机几何来源](../evidence/geometry_source/measured_camera_audit.json)。
