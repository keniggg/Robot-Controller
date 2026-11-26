# 被动记录证据契约

本轮真实设备证据仍为未知。接线能力经模拟和冻结代码验证；模拟 owner 的 `simulate=false` 仅用于走生产 read 分支，来源始终是 `synthetic_fixture`，不能改标为实采。

| 项目 | 来源与保存位置 | 证据边界 |
|---|---|---|
| 相机 owner | 真实 manager/pipeline/rs 的进程内私有身份哈希、runtime_profile.device | 私有身份不是硬件序列号；序列号未存时未知 |
| SDK 帧号/时间戳 | owner `_raw_frame_diagnostics` 的 SDK frame_number、timestamp/domain/fps、可用硬件元数据 | 不从 ROS header 或观察顺序推算 SDK 帧号；SDK 内部总采集数未知 |
| 版本 | 原文件 manifest、候选 diff/源码包 SHA；未来会话保存实际 owner read 方法和 runtime 源码身份 | 这不证明当前进程已加载候选版本；本轮未部署 |
| 配置 | 既有 camera 配置及 owner profile 的 canonical JSON、SHA；source_begin/end owner 快照 | 配置值和既有启动读回分开；不新增实时 get_option 查询 |
| 预设 | profile.mode_depth_preset、既有 baseline 字符串及其 SHA | 内存 baseline JSON 与原文件字节哈希不能混同；缺字段未知 |
| 高级参数 | 开始/结束时借用已有 advanced 对象，保存 serialize_json 原字节、SHA、owner、epoch、单调时刻 | 仅边界读回引用，不冒充逐帧新查询；期间是否外部变更不能仅凭两端相同排除 |
| 分辨率/帧率 | 各平面 shape、SDK profile、实际 SDK 行 | 配置 fps 不等于实际吞吐；有间隔才可另行计算 |
| 深度单位 | 已存 SDK depth_scale_source 与 m_per_unit | 本轮不查询设备，缺读回即未知，不用默认 0.001 补齐 |
| 内参/外参/对齐 | 原 profile、SDK 对齐 owner 证据、固定 injective rectification 映射/摘要 | 不重新标定，不拟合 TF，不将 align 或映射视为原生深度 |
| 各级滤波 | 已配置顺序/参数 + enter/complete/error + 原 read diagnostic | opaque SDK 内部状态未知；进入后异常可能已经更新历史，即使未返回滤波帧 |
| 资格 | 原编码器/模式 gate 的一次计算结果、原全局/区域视觉诊断 | 不重复调用 gate，不提高资格、不更改门限 |
| owner/epoch/reset | read 前后 epoch、私有 token、实际 reset 原因/时序、区域 reset 观察点 | reset 后不能倒推这次 read 在 reset 前未被滤波；完整初始 SDK 历史仍未知 |
| TF/反馈/连续命令 | 原 SDK/accepted 回调的消息，以及仅在 opt-in 时添加的 TF/TF_static 订阅；raw ROS bytes、definition、type/MD5、publisher、header/到达时刻、sequence | callbacks 与发布/设备内部事件不等价；没有发布者序号或传输证据时，源端发布总量和丢失数未知 |
| 原始/处理后帧 | color_native、depth_native、depth_aligned_unfiltered、depth_rectified_unfiltered、rgb、depth_processed 分文件；manifest 与数据 SHA | native 是 SDK 交付的原生 Z16，不意味着禁用了设备固件/匹配器/ISP；异常未返回的中间输出保持未知 |
| 耗时 | 原 read 各阶段 wall、wait thread CPU、源纳入截止、owner/排空区间、两个 writer 的计数与时间 | wall 含等待/调度；writer 可重叠；不声称纯计算耗时或在线性能已验证 |

## 四层计数

| 命名空间 | 定义 | 不能替代 |
|---|---|---|
| `source` | 截止前纳入的 read started/complete/rejected/error，以及进入/完成滤波和异常计数 | SDK 内部采集总数、成功发布数 |
| `publication` | worker publish begin/complete/failure/drop；RGB/processed-depth/aux publish API 的 begin/complete/error | 订阅端已收到、文件已写完、物理曝光数 |
| `observer` / `phase_event_transport` | 观察回调收到/入队/丢失；phase 事件传输为其中的子集 | 源 SDK read 数、writer 数 |
| `writer` | 源事件写入/失败、六平面帧 enqueued/written/rejected/overflow/write_failed | 发布成功数或采样预算自动完成 |

`context` 另列本观察器在窗口内收到的各类消息数；开始前最后一条引用用 `pre_recording_context=true` 标明，不混入窗口消息数。source_tape 保存每条已入队上下文，不只保存逐帧最近值。消息序列只是本观察器到达顺序。

守恒检查为：observer_received=enqueued+dropped；enqueued=writer_events_written+writer_event_errors。封口对每个文件重新读回 SHA。frame writer 另有自己的守恒与 seal。`evidence_integrity_complete=true` 可以表示一个故障现场完整保存，不能把故障改写为采样成功。`capture_accepted=true` 还要求确认预算达到、源输入无拒绝/错误、无未结发布、所有成功输入写齐；物理精度始终不由此证明。

## 历史与异常

开始被动记录不创建或重置正在工作的滤波器，不重置视觉 anchor，不改生产门限。保留现有 owner 的初始历史为 `unknown`。对自然发生的全局和区域 reset 记录实际原因和 epoch；跨视角不默认连续，也不补造已经重置的状态。30+150 不决定历史处理或 warmup。

在进入 process 后抛错时，将“已进入”“是否完成”“历史可能更新”“输出是否可用”分开。完全无滤波进入的完整轨迹才允许 `filter_processed=false`；进入后失败为 `null`，至少一个 SDK 阶段完成为 `true`。清理异常覆盖首次异常时分别登记两者，历史重置不能洗掉之前的阶段证据。

保留的故障用例包括：wait 失败、进入但未更新、更新后异常、滤波后 clip/rectification、diagnostic 已标 complete 后异常、清理替换异常、时域 warmup 更新但未启用输出、区域 process 部分更新、区域恢复当前零像素被原门限拒绝，以及 writer/观察丢失。它们证明记录契约可表达这些情形，不证明任何旧现场发生过泄漏。

缺原始序列或完整初始状态时不伪造精确回放。后续比较必须冻结同一源输入、相同前处理与明确相同的历史策略；原生和处理后深度分开保存。不得把视角 A/B 改名为预设对照，或把旧数据改标为新预设。
