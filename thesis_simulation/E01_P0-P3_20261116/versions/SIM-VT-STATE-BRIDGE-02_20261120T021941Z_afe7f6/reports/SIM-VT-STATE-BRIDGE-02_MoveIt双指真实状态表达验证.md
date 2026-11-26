# SIM-VT-STATE-BRIDGE-02 MoveIt 双指真实状态表达验证

基于实际 MoveIt **1.1.16** 的 `RobotModel`、`RobotState::setVariablePosition` 和 `RobotState::update`。输入唯一来源是 SETTLE-03 第 128 步、0.25600000000000017 s；以关节名保留所有六轴弧度和双指米值。探针独立编译，没有规划器和碰撞调用，不走原单指命令接口；关节机械范围均以冻结 URDF 实际读出。

| 原 URDF 实测对照 | 左指读回 (m) | 右指读回 (m) | 能否原态且合法表达 |
|---|---:|---:|---|
| 封存输入 | −0.02499954624715729 | 0.02500044422391421 | 源观测 |
| 先左后右，`update` | −0.02500044422391421 | 0.02500044422391421 | 否；主关节写入触发镜像传播 |
| 先右后左，`update` | −0.02499954624715729 | 0.02500044422391421 | 两槽可暂存原值，`satisfiesBounds(0.0)` 也为真；但与本模型 mimic 方程不符 |
| 再写同一个真实右指值，`update` | −0.02500044422391421 | 0.02500044422391421 | 否；原模型重新传播 mimic 并覆盖左指 |

原模型的解析依赖是 `left_finger = -right_finger`，零偏置。输入镜像残差约 **0.897977 μm**，所以“原模型能按某种写入顺序暂存两值”不能推出“原模型能表示符合自身约束的同一真实状态”。探针明确记录原模型的 `exact_native_state=false`；没有把左最后的状态交给 FCL。代码 [原名义双指读回](../source/observed_state_bridge_v2.cpp) 只调用公开 API，不写 MoveIt 私有存储。现有原命令单侧 0.025 m 门和生产 mimic 从未修改。

在此实际证据之后才生成只读 URDF。差异仅为删除 `left_finger` 的一个 mimic 元素，位置范围、轴、关节原点、网格和 SRDF 原始规则保持不变。该研究模型能独立表示两个观测值，但不能替代原生产轨迹或执行模型。关于所加载 MoveIt 碰撞网格与冻结 MuJoCo 之间的几何门见[几何一致性报告](SIM-VT-STATE-BRIDGE-02_只读状态模型及几何一致性.md)。

开发过程中第一份 probe 停在网格解析检查：原模型包含 `tool0` 的可视球体，但这个球体没有碰撞几何。第二版只重绑定 mesh 的本地资源路径，保留球体及其他原组件；模型 ROS 日志前缀与结构化 JSON 分别保存。历史失败日志仍留在独立原始运行目录。

隔离执行结果：[原模型实际读回](../runs/original_state_v3/native_stdout.json) · [只读模型实际读回](../runs/observed_state/native_stdout.json) · [单元素源码差异](../audit/observed_state_only.diff) · [实际加载几何清单](../evaluation/native_loaded_shapes_equivalence.json)。只读模型对所有 8 个具名关节读回的 binary64 数值均与请求一致；`satisfiesBounds(0.0)=true`、`model_left_is_mimic=false`。原生两模型实际实例化碰撞几何均为 10 个链接、10 个网格，资源、尺度后的顶点、三角形索引和碰撞局部原点逐值相同。该比较只说明去除 mimic 没有改变原生加载几何，不可据此宣称每个原生网格与 MuJoCo 碰撞模型相同。在这两次读回中都没有调用 FCL 或任何运动接口。
