# 到位取证队列 8→32：下一有限验证建议

这是只读审查及后续建议。当前 1567 完整任务、现行 source1562 和所有服务均未改变；没有运行新测试或物理步骤。精确文件、实际审计和本次读取快照见同目录 `READINESS.json`。

**准备程度：已有可信的录制核心对照，尚缺新来源上的完整 hook/child 验证和在线任务验收。** 候选 `arrival_input_capture_slots32.py` 的 SHA256 为 `46ccb6a03442b07a6b75f6f98e778624841693b51d89c85a3d4d975857034400`。与当前 observer 相比，文件字节只有两处改变：实际队列 `maxsize=8→32` 和配置记录 `queue_items=8→32`。没有修改算法、记录值、截止或物理参数。

## 已有实测及不能推出的结论

`observer_replay_r1543/results.json` SHA256 为 `63ac071591c4dca2d5db462b84750656d8b56a0080fe338298ad40765d3eb4bb`。实际隔离 rc0、无来源变化/违规，当前候选、基准和 replay 的实际导入 SHA 与原冻结值一致。三例全部通过，外壳耗时 9.808 秒：

| 同一批已保存输入、构造 writer gate | 落盘 | 丢弃 | 接纳 pending 峰值 |
| --- | ---: | ---: | ---: |
| 原 8 槽，32/32/27 条突发 | 24 | 67 | 10,905,711 B |
| 32 槽，相同突发 | 91 | 0 | 26,336,335 B |
| 32 槽，重复最大已保存记录，超过字节上限 | 13 | 1 | 62,549,032 B |

第三例在队列仅占 13 槽时仍拒绝第 14 条，证明 64 MiB 字节门限没有随槽位扩大而放开。保存值、数组 dtype/shape/原 strides/writeable 和 NPY SHA 按实际记录核对。该实验使用 91 条已有记录，writer 调度由有限 gate 构造；没有重放原 110 次调用、生产算法或物理。每段先在测试外壳内等待最多 10 秒排空，再调用原 2 秒 close，所以**不能证明在线 2 秒关停一定足够**，也不能把这些数值解释为提速结果。

历史 1530 是 91 条保存、19 条丢弃；1554 是 86 条保存、24 条丢弃，两轮均按不完整保留。其错误都是合并的 `bounded capture overflow`，分别记录最大 pending 11,232,327 / 14,117,207 B，封口时 pending0、writer 已退出。槽位突发溢出是有根据的候选原因，但旧日志没有逐次记录四个拒绝分支，不能把每一条丢失都断定为 queue.full。

1567 当前配置仍明确为 8 槽。observer 代码没有逐次 `events.jsonl`；最终 dropped/error 统计在 `results.json` 封口时产生。当前目录的部分 record 数量不能证明丢弃为零。本次只读快照已经保存读取时间与阶段，不将活跃文件当封口结果。

## 单因素接入边界

只在当前 1567 结束并保存实际结果后，由 root 决定下一轮。若继续解决其他时钟或物理故障，不同时叠加队列变更。若选择队列对照，保持已经验证的时钟修复、0.1 ms graph 调度、CPU2/4/2、场景、模型、速度、全部运动检查和算法来源不变。

新 source 只引入这两处运行时代码改动；旧 observer 完整字节及历史 manifest/结果保留。另建新的 `arrival_input_capture_record.json`：其 `source_files` 只更新 observer SHA；selection/perception_process、原 e24 caller、policy、SSD 实际身份和 2 秒 close 语义不变。新 record 及其 manifest pointer/canonical entry 必须精确声明，不能改写 r1500 旧 record。测试适配文件如保存在 staging，应加入单独 test_manifest；不能假称旧 26 项已覆盖新字节。

64 MiB pending、32 MiB 单记录数组、512 MiB 持久化、2048 记录、96 帧、2 leases、16 freeze、每帧64 appearance、2 秒 observer close 均保留。64 MiB 是**已接纳 pending 的计数限制**，不是整个进程 RSS 上限：快照在准入前复制，writer 的编码缓冲、原算法数组等另占内存。32 槽能容纳更多短时积压，却不增加写盘吞吐；可能增加排队尾部和关停负担。本轮不加入数组去重优化、异步提交或额外等待。

## 最小验证范围

建议四文件共 **83 项新执行**：原 observer12、freeze14、arrival child27、candidate selector30。实际 1571 的 selector 与 arrival child 审计都导入了 writer；node_pipe4 只导入未变 selection，没有导入 writer，保留其原 1562 执行身份和精确依赖即可。无需仅为凑回 61 而重跑它。

原 26 项的源码与 r1469 冻结副本逐字节相同。其中 freeze 测试有两个与 8 槽绑定的地方需要明确适配：

- `test_eight_item_queue_overflow_never_suppresses_original_freeze` 应核对候选的 32 槽/配置，并继续强制 full 后证明原调用一次、同一返回/异常、数据不完整；可以重命名，但预先记录旧新 case ID 映射。
- close 的 `queue_full=True` 分支原本用 2 条 freeze 加 `range(6)` 填满 8 槽。按实际 `maxsize - qsize()` 填满候选队列，仍实际断言 full，继续验证同一个 2 秒 sentinel+join 总预算、未封口标志及不可变快照。不能删掉该负例或放大预算。

其余正负例保留，尤其默认关闭、隔离/SSD/source 不符拒绝、observer 不调用 features/TF/反馈、不重做算法、异常对象身份、close 不掩盖结果。四文件独立 collect 后按冻结 ID 清单执行、无遗漏/重复/skip。资源按届时实际负载选择；child 两文件须继承现有选策的 CPU4..11 八核预算，不能机械复用旧 r1469 的两核配置。当前物理任务运行时不执行这些测试。

1543 的三例可以作为同一候选完整字节的历史录制核心证据保留，不重复运行取更好的结果。它补足真实32槽突发和字节上限负控，不替代上述 hook/child 测试。

已只读核对以下组的全部现有 imports：loader246、codec200、affinity50、qualification7、caller118、CPU evidence5、ARM evidence27、clock35，均没有导入此次 writer 或将要适配的 observer 测试；qualification 的47项绑定也没有 observer。可在接入前核对真实依赖字节后保留各自原执行来源，不把它们重标为新 source 验收。clock35 仍引用1572更正与原1561 raw，不能改写旧失败汇总。

## 后续一次完整任务怎样算有效

新运行必须实际加载新 observer SHA、新 selected record，配置报告32槽；使用全新的任务、session、输出和 owner。原物理30、caller绑定、诊断完整性和性能分别报告，不能用诊断完整替代物理成功。

完整取证仍要求现有准则：wrapper installed/complete，零 adapter errors、零 dropped/errors、pending0、writer 已退出、unsealed0，receipts 数量与 enqueued/durable 一致；每个保存记录/数组按 SHA 核验，freeze 输入/返回按真实调用编号一一对应。应直接复用这项验收，不降低门限。无输入或只有部分文件不能算完整补视取证。原任务记录、模型、时间和执行检查继续保持；抬升、真机和实时验收不由本轮推出。

若仍丢记录或 close 不完整，原样保存并停止这一因素的自动重试，再依据该轮真实计数定位。**历史19/24条没有保存的内容不会因新一轮通过而恢复，也不得由重放补成“当时已录到”。**
