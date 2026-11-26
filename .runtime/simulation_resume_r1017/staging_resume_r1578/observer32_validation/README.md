# observer32：83 项受影响检查准备版

本目录只含准备版测试和有限执行外壳，尚未 collect 或执行。当前 1583/source1562 使用的 observer8 没有改变。数组引用诊断候选是另一因素，不由本包接入。

固定四个文件共83项：原 observer12、freeze14、arrival child27、caller selector30。`TEST_INVENTORY.json` 从实际1469/1571清单映射而来；运行时先 collect 精确核对，再执行并核 JUnit、实际 imports 和无 skip。node_pipe4 实际未导入 writer，原1571结果保留；1543三例离线对照保持原值，不重跑。

`tests/test_arrival_input_capture.py` 与原文件逐字节相同。freeze14仅改两处容量相关假设：队列/配置必须为32（记录原case ID改名映射），以及在stalled writer负例中按实际剩余槽位填满队列。原2秒 sentinel+join 总等待预算、异常对象身份、未完成标记和不可变封口检查保留。

默认 `python3 -B -s check_observer32.py plan` 仅展示准备清单。真正 `run` 需要 root 在当前任务封口后明确选择队列单因素，创建/应用新的精确 source 和 arrival record；运行外壳自身不应用任何源码，也不控制服务。现行8槽代码无法通过候选SHA检查。

未来 source 的精确约束是：source1562只改变 `arrival_input_capture.py` 为已测候选 `46ccb6a03442b07a6b75f6f98e778624841693b51d89c85a3d4d975857034400`；另加新arrival record及其manifest选择指针。新record仅writer SHA改变，其余字段及旧record全部保持。测试修订只加入本次test_manifest，不能同时调整时钟、吞吐、close或其他算法因素。

未来 source plan 需要 `previous_manifest`、`source_manifest`、`changed_sources`、`added_sources` 和 `closed_prior_task`，最后一项精确引用 source1562 且 `cleanup_complete=true` 的root封口review。若该计划接口需要调整，先静态审核，不能跳过当前任务已停止条件。

执行命令须显式给出 `run --source-manifest ... --expected-source-manifest-sha256 ... --source-plan ... --expected-source-plan-sha256 ... --continuation ... --expected-continuation-sha256 ... --output <全新SSD campaign子目录> --expected-preparation-sha256 ...`。路径/编号由 root 最终选择；本包没有预占SSD输出。新continuation必须与当前控制记录一致。默认最多4个独立文件worker，共享现有CPU4..11选策，留0..3给宿主；按实际内存/负载/IO压力降为1，单次collect/run外层120秒、无自动重试。该并行数来自4个独立文件，不是沿用旧默认4核。

所有结果保存原始审计及JUnit；单shard失败保留已观测计数和错误，不重新取好值。83项通过仍只是observer/child契约，不能宣称在线2秒close必然排空、历史缺失记录可恢复或完整抓取成功。
