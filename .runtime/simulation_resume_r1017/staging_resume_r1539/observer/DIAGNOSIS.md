# 1530 到位观察录制丢弃：有限队列参数对照

当前 active1521 未变。这里只准备代码及固定输入清单，没有执行测试、服务或物理运动。父代理是唯一执行者。

1530 的结果保留为不完整：到位处理6次、冻结2次、91条落盘、19条丢弃。19条均记录 `enqueue / ValueError / bounded capture overflow`；该条件合并了 closed、2048条限制、64MiB pending限制与8槽队列满，历史日志未单独记录各拒绝分支，所以不能逐条确定原因。实际峰值pending为11,232,327字节，最终pending0、writer封口，91条远小于2048条；队列槽位的突发溢出是强候选原因。缺失19条不能恢复，不把现有91条当成原110条调用序列。

91条保存记录包含transform31、ack6、source6、feedback6、observe6、appearance_input6、appearance_return6、observe_return6、request_callback5、request_callback_return5、measurement_end4、freeze_input2、freeze_return2。第三、第六帧的measurement_end没有落盘。单个已知第一帧已经有12条保存调用，说明一帧产生多条记录；并不能据此恢复其真实瞬时队列深度。

总复制墙钟76.10ms、复制线程CPU62.26ms；后台writer累计墙钟3.464秒，918次数组复用、255份唯一数组。每次enqueue复制数据，writer重复np.save、SHA和缓存命中文件校验，是另一个成本来源。后台累计耗时不能当作主线程阻塞耗时，本轮不把数组处理优化混入槽位对照。

`arrival_input_capture_slots32.py`仅将队列及其配置记录的8改32，64MiB pending、32MiB单记录、512MiB持久化、2048记录、96帧、2 leases及2秒close预算均不变。这是独立参数对照，尚不称源码错误修复或完整任务通过。

`fixture.json`冻结91条原记录、255份数组及其SHA。`replay_observer.py`还原实际已存数值/结构、原dtype、shape、strides和writeable属性；包含24个负stride数组，固定输入没有零维长度数组。重新复制后先核对语义结构和原NPY字节SHA，再调用原enqueue/writer/close。动态dataclass只是固定录制值容器，不运行生产算法。

三个预先声明用例：

- 同一91条按32/32/27分段，在writer第一次queue.get前用事件阻塞；原8槽预计入队24条、丢弃67条，是构造调度负控。
- 相同输入及相同writer gate下32槽预计入队并落盘91条、零丢弃；每段预先要求总字节低于64MiB。
- 32槽下重复最大已存记录，在槽位尚未耗尽时超过64MiB pending，仍须拒绝并将结果记为不完整。重复记录是明确构造的负控，不是历史观测。

每段gate释放后，测试最多等待10秒后台写完，之后才调用原2秒close。因此本次检查保持close源码和数值，没有验证真实在线负载下2秒关停足够，也没有证明32槽对所有运行不溢出。安装hook在该录制核心对照中关闭；不声称原函数调用语义已重新验收。

运行入口 `run_observer_replay_r1543.py` 只由父代理运行，写入新 `observer_plan_r1542.json` 与 `observer_replay_r1543/`。使用现有内核隔离、CPU6/7、单worker、120秒外层上限、20GiB空余与当前continuation存储身份检查；test_manifest追加staging源码并核对实际child import。当前source1521、生产源码、历史结果均保持。

若后续采用32槽，再单独更新arrival source-binding记录并执行受影响的observer、freeze observer与wiring检查；原测试中两个8槽假设需按候选策略明确调整，不能将旧测试结果说成候选通过。不为本次短对照重跑物理或全部历史246/200检查，也不持久化所有RGB-D帧。
