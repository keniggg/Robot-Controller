# C 场景入口拒绝的只读回放方案

R1364 的 C 场景在真正运动前停住。原任务接口收到当前视角的 `CONTACT_EXECUTION_PLAN`，当时驱动处于新鲜的 `PENDING:COMMAND_SYNCHRONIZED`。原控制许可只接受远场观察计划作为未确认驱动的有限启动前缀。本次安全拒绝符合该许可。规划器与启动调用方之间同时存在入口兼容缺口，调用方把当前有效计划提交给了该状态下无法启动它的任务入口。

## 只读证据

- 旧归因报告 `staging_resume_r1449/case_c_diagnosis/REPORT.md`，SHA256 `ba9e93590d6d763aec26707c424d863143d818400eafd543e9615aa30b751acc`。同目录 `diagnosis.json` 的 SHA256 为 `8eb17accd3400486d229603ede6f20ec12a989f95c86032f0663821582270847`。其中九份源码的哈希已重新核对，均匹配历史 R1341、现用 R1646 和工作树实际文件。
- 活动目录内 `link_r1362/experiments/gpu_render_task_r1364/physics/production_graph/original_attempt/events.jsonl` 的 SHA256 为 `2dcb4edc2bb564ce9ce8b85604f45b8b42956116da67290a1d391abb943c3ea3`。第 12、14 行两次确认同一 plan ID 的 `validation=VALID`。第 15、16 行在启动源时间 `1794548615757074134` 后 2 ms 得到原拒绝。
- 同目录 `results.json` 的 SHA256 为 `3894462f58777f491842a1538f1e2486b058a2e8bcadf03cb138ef76c0cb24a6`。其中实际预览和执行计划的序列化 SHA256 均为 `14082995e932ee1589f2de9424d84b31e30a075cf46cc6f39c1b30a442668b23`。驱动在启动前 90 ms 发布原始待确认状态，执行计划在启动前 68 ms 发布，最近实际目标反馈在启动前 134 ms 发布。
- 同目录 `virtual_feedback.jsonl` 的 SHA256 为 `95f04f81890799dcd482f0e723a3769881b32c895a9a4a846131dceb1838510a`。第 593 行为第 14,901 个物理步的实际待确认状态。首段预检消息的 SHA256 为 `0a6f6ff903067afa0157cbf40f78d058389800750ea95d6ccceeed74e2d0c3d4`，记录真实反馈与控制 epoch，`freeze_count=0`，提交动作数为零。原任务并未调用驱动确认服务。

`mode_aware_grasp_runner.py` 在补视策略下允许两种计划进入原启动服务，`runner_contract.py` 分别验证各自的测量来源。当前计划查询成功只证明计划有效。驱动许可由 `grasp_task_node.py` 另行检查，原识别器没有把待确认当成观测不足。C 有 32 个桌面候选，历史预检回绝启动补视路径，选中了可审计的当前视角接触计划。

## 限定的回放

复用 `simulation_validation.transport.ReplayTransport` 的隔离传输和现有原模块加载方式。固定 R1646 源码、历史 C 计划及请求的原始序列化字节、目标反馈、实际参数和策略，保留所有消息内时间戳。恢复参数时应用原任务的进程内覆盖，其中自动模式为历史实际的 `/gui/joint_direct_mode=false`。把历史接收时间和只有发布时间的记录分别注明，拒绝把发布记录写成精确订阅者回执。

首例用原存档的新鲜 PENDING 状态。只验证原入口在完整计划校验后返回同一拒绝。第二例只把同一个存档 PENDING 状态的有效接收年龄置于原 2 秒上限之外，作为明确标记的合成时效反例，并保持计划和目标来源时间不变。它应在计划校验之前拒绝 `ACTUATION_UNCONFIRMED`。两例均应保持零冻结、零执行、零驱动确认调用。尚未实现或执行回放，任何所需的真实输入缺失都按证据不足记录，不能填补许可或运动成功。

已有 A 场景的经审核 `FAR_FIELD_OBSERVATION_PLAN` 和其独立真实反馈作为历史正对照。它自己的来源和身份都保留，不能移植到 C。严禁替 C 刷新计划、伪造 CONFIRMED 或把 CONTACT 重命名为远场观察计划。这项回放只核对启动契约，不产生补视或闭合结果。

当前最早未解事实是：同样冻结的 C 输入交给 R1646 的当前感知和规划链后，第一份正式提交的计划仍然是 CONTACT，还是会由新链路的实际测量证据触发合法 FAR_FIELD。入口相关源码未变，感知与图接线的版本有变。历史报告和窄范围回放都无法回答当前的规划选择。
