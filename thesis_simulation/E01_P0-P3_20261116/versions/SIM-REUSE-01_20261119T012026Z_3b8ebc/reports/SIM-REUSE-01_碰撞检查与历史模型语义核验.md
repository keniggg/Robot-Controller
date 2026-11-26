# SIM-REUSE-01 碰撞检查与历史模型语义核验

**P0 的 12.60 mm 起点阻断来自原 A 模型已审查的基座装配对。** 本轮离线适配器只把该对改为记录诊断，保留全部 63 个其他对参与独立检查。重放同一冻结路径后，首个剩余见证为 `robot_self:Link1~Link2`，静态凸包重叠约 27.62 mm。新策略的独立运动许可仍为 **BLOCKED**。

## 装配排除来源和范围

生产 MoveIt SRDF `alicia_d_descriptions.srdf` 第 44 行将 `Link1/base_link` 标为 `Adjacent`，其完整 SHA-256 与已验收 A 组件和任务 1583、1599 记载一致。A 来源 URDF 的 `Joint1` 在固定底座与 Link1 间绕 Z 轴旋转，关节安装原点为 (0, 0, 0.1295) m。两个装配 STL 在原 A、通过任务、失败任务和论文模型之间逐字节一致。

原 `simulation_validation/a_model_semantics.py` 35–50 行只有在 `world` 的唯一直接活动碰撞几何是 `base_link` 时才恢复该排除。桌面属于独立 `detected_support` 刚体，目标属于 `diagnostic_target`。编译模型中 `world` 和 `Link1` 各仅有一个活动碰撞网格，编号为 1 和 3，唯一的显式排除签名为 `[1]`。适配器调用原 `restore_semantics` 在内存复算此规则，同时核验本次模型包、模型 XML、SRDF、编译层体和网格映射。排除按两件碰撞网格生效，无空间裁剪区域。它有该 A 仿真装配对的来源依据，无法从凸包距离推断真实装配的局部公差。与 MuJoCo 默认父子过滤不同，`world` 为默认父子过滤的例外。 [MuJoCo 3.2.3 碰撞选择](https://mujoco.readthedocs.io/en/3.2.3/computation/index.html#selection)

## 模型与静态复验

所有模型使用同一份 P0 封存公开机器人姿态，目标和桌面保持各模型自己的既定初态。每个模型调用一次 MuJoCo 位置阶段查询原生接触，核对时间、关节和 ctrl 前后一致。原生接触列表与独立几何有符号距离分别保存。

|实例|模型 SHA-256 前缀|显式排除|基座–Link1 原生接触数|
|---|---|---|---:|
|A_imported_static|`cc2cf099ce36`|无|1|
|A_qualified_component|`9cbe90da4ce7`|`world/Link1`|0|
|task1583_source1562|`2f7b9f6f3d52`|`world/Link1`|0|
|task1599_source1592|`2f7b9f6f3d52`|`world/Link1`|0|
|SIM-E02-B_carton|`e2821dfa90f2`|`world/Link1`|0|
|SIM-E04-B-IFACE|`e2821dfa90f2`|`world/Link1`|0|
|SIM-E04-B-P0|`e2821dfa90f2`|`world/Link1`|0|

原静态 A 是恢复装配语义之前的导入体。已验证的动态 A 组件和任务 1583、1599 都恢复了同一个显式装配排除。1583 与 1599 使用逐字节相同的模型 XML，因此该对的语义不解释 1599 失败。SIM-E02-B carton 的 XML 与 IFACE、P0 逐字节相同。P0 的差异在独立诊断器主动保留了该对。归档的 P0 记录及模型原样保留。

## 逐对处置与可复用边界

原 64 对含 44 个自碰对、10 个机器人与桌面代理对和 10 个机器人与目标代理对。只将已审查的 `base_link~Link1` 从独立间隙和否决计算移到诊断，保留 43 个自碰对、8 个机械臂—桌面、2 个夹指—桌面、8 个机械臂—目标和 2 个夹指—目标。全 64 对的原始重叠和判定在 CSV 中。原模型的隐式非世界父子过滤影响 10 对，这些对在独立研究检查中仍然保留。MoveIt SRDF 的其他 `Adjacent` 或 `Never` 记录保留为来源信息，不能自动成为此凸包扫掠检查的豁免。原来不进入 64 对的同刚体那一对在 JSON 另列。

源于安装几何或已有默认过滤的后续见证，仍须在需要扩展独立授权时逐对核证。桌缘、支撑结构、真实轨迹误差和动态停止等证据缺口独立存在。现有 MoveIt/FCL 规划或原 MuJoCo 组件回归可使用各自冻结守卫。本次独立适配器未实施原仿真物理运动，也未接入执行器。新策略继续要求独立、与具体风险相符的验证。

[逐对碰撞处置表](../audit/collision_pair_dispositions.csv) · [数值核验与原始 SHA-256](../audit/assembly_semantics.json) · [只读复验脚本](../scripts/audit_assembly_semantics.py)
