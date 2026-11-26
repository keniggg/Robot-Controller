本次只读 CPU 分组复核：9份startup回执通过，物理/传感4、5；graph/perception6–9；prediction10、11。

前94条采样中，私有执行角色未见4–11预算外CPU；原计数中的93条预算外线程观测均来自本轮command记录的宿主命名空间，不能作为物理worker越界。原samples/helper/reviewer保持不变。六向主线程6–11与graph/prediction共享，其附属线程实际保留10、11。

当前工具环境/proc未见PID不代表宿主进程退出；此前“已退出”的表述撤回。运行状态由唯一owner核实，本报告没有审结任务，也不宣称性能或实时验收通过。

读进程字段累计wall2.403秒、CPU2.399秒，平均25.56ms/样本、最大40.76ms；仅是采样函数开销，未测相对旧采样器的增量成本。完整证据、94行前缀哈希与未来按私有命名空间分组的修正范围见READ_ONLY_FINDINGS.json。
