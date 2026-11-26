# TF、反馈、命令与时间契约缺项

原被动 runtime 的 live 分支只要求 `sdk_command`、`accepted_feedback`、`tf`、`tf_static` 四个 key 已缓存，并要求既有 encoder gate 为 true 且其观察时刻距当前不超过代码原有 0.25 秒。它不验证 TF 内容、完整链、全窗口覆盖或所有消息的新鲜度。本轮未新增生产阈值；新研究副本的真实 live 分支被关闭，模拟开启成功不能充当该真实分支的验收。

| 验收项 | 已有软件证据 | 尚需的证据/约定 | 本轮结论 |
|---|---|---|---|
| 所需 TF 链 | 保存消息和 type/MD5、原序列化、header、publisher、到达 sequence | 依据明确的源/目标 frame 契约，确定机器人参考 frame、TCP/末端、相机安装 frame、color/depth optical frame 的实际连接；明确哪些边来自 SDK 外参、静态标定、动态反馈；不能默认某个 frame 名就是正确链 | unknown |
| TF 内容有效性 | key 存在、原消息可读 | 每个关键时刻的连通性、方向、单位、可逆性、有限值、版本/owner 与实际相机一致；空消息、错误 frame、其他发布者不能通过 | 未实现对应验收 |
| 全窗口动态覆盖 | 逐条收到的事件及最近引用 | 在纳入窗口起止、每次 read/滤波/处理后配对时刻有可审计覆盖；断流、跳变、乱序、区间外引用和插值依据需明确 | unknown |
| TF_static | 最后一条缓存及收到时刻 | 完整静态边、owner/版本、锁存语义和在整个窗口不变的证据；不能用单条 key 证明完整静态图 | unknown |
| 时钟关系 | SDK timestamp/domain、host read-completion stamp、monotonic 到达时刻分别保存 | SDK 与 ROS/host/exposure 的映射、偏移/不确定度和容许关系，含时钟跳变处理；不能把 host 完成时刻当曝光时刻 | 未标定/未确认 |
| accepted 反馈时效 | 原 gate 结果和消息原件 | 与实际 SDK/控制 owner 绑定、内容/关节顺序/单位合法、header 与到达时间全窗口覆盖；不能只凭 key 曾出现 | unknown |
| 连续命令 | name/position 与起始命令不同则停止记录 | 发布源身份、命令/执行反馈确认、持续静止保持证据、流断开/缺帧/变化含义；同命令不保证物理静止 | 未做真实验证 |
| 新鲜度预算 | 仅保留原 encoder-cache 0.25 秒检查 | 动态 TF、反馈、命令的时间基准、实际频率、延迟/队列预算和验证方式，应由对应测量/协议确定 | 不擅自设置新数值 |
| 源端与观察端总量 | owner 纳入 read、发布 API、观察、writer 分层计数 | 不能由观察计数推断发布者总量、消息传输无丢失或 SDK 内部采集总数 | 保持未知 |
| capture_accepted | 技术预算/文件/计数条件 | 不能替代 TF/反馈/时间或物理任务验收；新副本结果显式附 context_readiness=unknown | 新针对性模拟用例通过 |

本轮所有开启用例均为 `synthetic_fixture`、`simulation_only=true`、`external_access_allowed=false` 且离线守卫生效。即使模拟消息四个 key 全部存在且文件采样技术接受，context_readiness 仍为 unknown。后续任何真实研究记录启用需要单独授权、完整契约和对应证据，不进入正式抓取流程。
