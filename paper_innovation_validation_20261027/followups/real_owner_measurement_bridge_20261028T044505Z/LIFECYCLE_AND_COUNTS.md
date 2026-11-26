# 截止、在途、排空及计数

| 时段 | 起点/截止 | 处理与终态 |
|---|---|---|
| 纳入 | bridge 建立时 host monotonic 起算；第 N 个源 read 被纳入，或 T 到达，或观察故障 | 冻结 source cutoff，拒绝新记录纳入；不是机械臂/相机停止命令 |
| 在途收尾 | cutoff + 明确 inflight_sec | 已纳入 read 继续保留 stage、历史可能更新、原异常和返回；timeout=FAILED，不等待 SDK 永远返回 |
| 排空 | 已纳入 read 结束后另计 drain_sec；无在途则从截止起 | 等 owner_interval_done、全部发布终态和已纳入上下文；关闭输入，排空 bounded writer；不能用 Queue.join 无限等待 |
| 采后窗口验收 | writer 已终止且有控制回执后 | 验证字节/SHA/计数及 source/context 联合窗口。只在全窗口 pass 时独立写 RECORDING_INTEGRITY_SEAL，仍不表示科学/实物成功 |

T 不含在途和排空，两者独立登记。尾部 advanced 边界读回在 owner thread 上，受剩余 drain 截止约束；单独 owner_operation 标记避免把阻塞读回锁住 watchdog。源截止与 observation_cutoff、drain_deadline、terminal_monotonic、实际子进程状态分别保存。时间基于调度可用的 host monotonic；0.01 秒 watchdog 检查周期不是系统硬实时或最坏时延证明。

如果 read 在截止前被纳入，即使 N 已满，也必须保存其完整后半段。读错误发生在已进入滤波/可能更新历史之后，PhaseJournal 保存 enter/complete/error 和 trace_complete；不强记“未滤波”。cleanup 异常也保留原语义。observer 出错只失效研究记录，不替换原 read 返回对象或异常对象。

错误优先于正常预算截止：source_budget 后发生 writer/observer/source/publication 故障仍 FAILED。超时会 kill 记录器自己的 writer 子进程，保留部分数据和失败控制回执；不会 kill owner、操作设备、制动或改变运行锁。若 owner read 未返回，保留桥与独占 lease，不能宣布 owner 已停止或强拆 hook。内核不可中断 I/O 或主进程调度暂停不能由 Python 提供绝对停止保证，实际状态必须保留。

writer 子进程只写 PAYLOAD_CLOSED（success_seal=false）；被超时终止后迟到的文件不能自行升级为成功。控制终态缺失/失败、在途未结束、队列损失、写错、发布缺终态、源拒绝、计数不守恒、SHA 改变均拒绝成功验收。子进程 flush + 文件读回 SHA 证明当前读回一致，不宣称掉电耐久性。

| 层 | 明确计数 |
|---|---|
| 源 | 纳入的 read attempts、complete/rejected/errors、filter entered/completed/errors after enter/completion；不等于传感器内部曝光总数 |
| 发布 | read 层 begin/complete/failure/drop/not_due 终态；每组件 begin/complete/error；不等于 transport ack |
| 观察 | received/enqueued/dropped、上下文各流计数、全局观察序号、late_events（关闭区间之外） |
| 写入 | events_written/event_errors/pending/acks、frames_written、payload closure、独立子进程退出状态 |

守恒：source_started=complete+rejected+errors；observer_received=enqueued+dropped；enqueued=events_written+event_errors+pending。采后完整性成功还要求 pending=0、pair/read 身份集合及发布终态集合一致、frame 数一致。事件数量不能当帧数，帧数不能替代每流消息数。源输入早于观察器的丢失/SDK 内部采集量没有计数时保持 unknown。

六平面独立保存：color_native/depth_native/depth_aligned_unfiltered/depth_rectified_unfiltered/rgb/depth_processed。raw 阶段的 SDK 两流身份及 native 像素 SHA 必须与同次 read 的 upstream payload 一致，processed 不能补 native。native 是 SDK 原生交付，不表示传感器固件处理关闭；初始滤波 opaque history 保持 unknown，不追加 reset。

时延：read/各 stage wall 时间包含等待与调度；SDK 帧号不连续只记已观察编号跳变。上下文 arrival、raw header、时钟映射和不确定度分开。writer_arrival_monotonic 这个沿当前实现的字段实际在附件写完、事件追加前采样，应理解为该写入处理检查点；不能当精确入队/磁盘持久化/ROS 曝光时刻。暂无真实 CPU/IO/队列时延数据，不从 synthetic 数字制定生产阈值。

队列条数和编码包字节双界，拒绝超限立即登记损失；这些界不是全进程 RSS 或硬实时保证。默认 128 items/64 MiB queue/24 MiB event 是资源保护上界，本次无真实启用；真实获批界必须明确，消息过大只失败，不能截断后伪造完整帧。
