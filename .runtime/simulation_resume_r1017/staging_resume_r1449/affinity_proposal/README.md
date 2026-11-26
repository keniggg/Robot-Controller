# 有限角色分配候选，尚未应用

本目录只准备代码、测试及补丁。默认 `allocation(cpus)` 仍为原 physics4/graph2/prediction2；没有修改当前 SV、1444 清单、全局环境或任何服务，没有执行测试或物理。

仅当来源清单含 `process_affinity_record` 且记录/源码 SHA、私有网络 namespace、固定八核预算和固定策略均通过时，选用 `physics2_graph4_prediction2_v1`。准备记录的 API 是 `record_for_current_runtime(cpus)`。对 `[4..11]`，角色变为 physics `[4,5]`、graph `[6,7,8,9]`、prediction `[10,11]`。记录须同时加入 canonical_source_sha256；记录与源码均用严格引用读取。没有额外命令行或环境选择器。

活动策略对 `/proc/self/task` 中当前进程的所有线程逐个检查预算、绑定并读回，最多 256 个线程、3 次稳定性扫描。已有线程不在预算内时，在绑定前拒绝；无法稳定或系统调用失败时不写成功回执。后续线程及 fork/exec 子进程从经验证的创建线程由内核继承，原 prediction 入口可明确切换至保留的两核。不会修改其他进程、已有外部子进程或主机服务。

代码接线已只读核对：物理角色在 `prepare` 前安装，图角色在 `ProductionSensorGraph` 构造前安装，prediction 在 evaluator 构造前安装。sensor 子进程原有 `inherited[-2:]` 保留，因此其使用 CPU 随父 physics 从 `[6,7]` 变为 `[4,5]`，应作为同一角色重分配的一部分记录。旧 parallel direction 分支有额外单核策略，A1394 未启用该分支；若以后启用，必须单独核对，不宣称本分配覆盖那里的独立选择。

新草稿测试 43 例，覆盖：默认关闭和原 API、非连续八核泛化、来源和 namespace 绑定、预算/记录/字段拒绝、现存所有线程、有限新线程扫描、越界先拒绝、不稳定/系统调用失败、以及在真实 kernel isolate 内验证新线程和 exec 子进程的实际继承。真实继承测试要求原隔离环境与固定预算，缺少条件时明确 skip；不能把 mock 部分当实际内核证据。仅做 AST/compile，实际运行和结果由父代理负责。

性能判断依据在相邻 `performance_analysis`。现有样本有 native 进程和 GIL/VMware 调度盲点，资源重分配不是已证实提速。待当前完整对照封口后，由父代理冻结一个新计划、检查来源依赖和必要测试，再决定是否执行一次 A 完整配置对照。不得混入新的 codec、时钟、门限、线程数或物理变化。
