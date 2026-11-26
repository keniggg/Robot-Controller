# TF与上下文内容、覆盖、时钟和未知状态

规则来源为用户最新请求、上轮TF_AND_CONTEXT_GAPS，以及封存候选源码；本轮不查询设备、不重新标定。`sources/path_mapping.json`保存原完整路径及SHA。以下新检查只决定研究证据是否完整，绝不提高生产资格。

| 规则 | 实现/依据 | 当前真实证据 |
|---|---|---|
| 必需链 | 实际reference、TCP/末端、相机mount、color/depth optical角色须明确；显式parent→child边、owner/publisher/version；连通、无环、每子frame单父；不猜frame名 | 全部pending |
| 内容 | 有界解码TFMessage/JointState原字节；type/MD5/definition SHA/原bytes SHA与内容绑定；translation米、有限值、非零且单位四元数、方向及版本匹配 | 原始消息/definition未交付；source中的订阅声明不等于现场定义已验证 |
| 四元数容差 | 数学上要求单位旋转；数值容差需要来源 | null；测试1e-9仅SYNTHETIC，不能提升为真实门限 |
| 静态TF | 所需边全部存在，早于窗口到达，锁存/完整图证据、有效区间涵盖全窗口，边值/版本不变 | 不能用一个tf_static key替代完整图；声明不等于已实测 |
| 动态TF与上下文 | 起止bracket、逐段gap、所有read/滤波stage/pair时刻的过去样本age及到达可用性；缺项/断流/乱序/重复/未来样本不通过 | 所需max-gap/max-age未实测，保持null；不外推、不隐含插值 |
| 时钟 | SDK/ROS/host/源event的domain、epoch、scale/offset、校准来源、有效区间、不确定度；时钟跳变/超区间拒绝 | 未标定；到达/host-read完成不当作曝光时刻 |
| 到达延迟 | 按映射不确定度给区间arrival−mapped_stamp±u | 仅有已存/真实样本才能量测；无数据不填0 |
| 命令和反馈 | 分别定义关节名/顺序/单位/header frame；实际控制owner、发布者、accepted来源与命令关联；完整消息持续保存 | command与feedback不是相同字段集合；实际绑定待核 |
| 原静止资格 | 保存原单次gate结果及时间，不重复调用provider | 缺失/false拒绝研究纳入；不把未知写true |

原 `sources/callpoints/stationary_depth.py` 使用Joint1..Joint6，accepted额外含right_finger；sdk_transmitted与sdk_measured header不同。新契约为每个流独立定义names/units/header，不硬把两者改成同一长度。实际顺序/单位仍须对应真实消息及控制协议；测试使用SIM_j1/SIM_j2/SIM_finger，不能据此确认真实硬件。

原StationaryDepthWindow门限：最新证据0.25秒、0.35秒窗口、至少3条、最大间隔0.25秒，SDK命令变化容差0，accepted机械臂容差2π/4096+1e-12、夹爪0.00025；这些**原文件逐字节保留，未导入执行、未修改**。本新上下文检查仅沿用原passive_runtime的gate缓存0.25秒条件，不重新作运动资格判定。新TF/反馈/命令age/gap、时钟不确定度的数值未从这个缓存阈值推导。

`context_adapter.rows_from_callback`接收**已经由owner/观察回调提供**的raw/definition/序号/发布者及明确binding，不调用ROS。静态有效期、关节单位、命令确认没有观测时传null，检查保持unknown。消息真实MD5/definition批准尚未建立，二进制布局测试不等于真实ROS兼容性验收。

`recorded_window.check_recorded_window`从完整源事件推导每个起止/阶段/pair时间，检查owner和同一clock epoch，不能只拿若干好帧或调用方挑选的required_times通过。它检查可见轨迹的结构，是否有源端事件在到达观察器前丢失仍须独立owner计数证明；观察序号不证明源端总量。

两个独立模拟层分别证明消息/覆盖规则及记录器接入契约。本轮未将模拟TF结果冒充真实source_tape的联合通过；封存writer原context_readiness=unknown保持。未来必须先绑定实际源事件时钟、采集全窗口上下文再作此文件联检，无法在check-only时提前证明未来段覆盖。
