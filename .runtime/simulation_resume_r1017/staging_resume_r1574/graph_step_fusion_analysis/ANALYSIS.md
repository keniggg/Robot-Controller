# 逐步 update → next_command 合并通信：只读设计评估

当前结论：值得做有限组件对照，但不是把 child 两行函数拼起来即可安全接入的优化。每个可合并边界最多省一次请求/响应；两个原方法、每步世界检查、实际控制写入和独立 commit_written 确认都必须保留。当前 1567 不接入本方案。本目录没有候选实现，也未执行检查、服务或物理步。

来源和实际数值逐文件绑定在 `EVIDENCE.json`。所读 graph、物理 owner、虚拟执行器、写屏障和相关测试，在历史 1521 与当前 1562 中字节一致；1562 仅时钟发布修复不是本方案的一部分。

## 1. 实际顺序，以及为什么不能直接融合

`a_physics_worker.py:712–834` 的稳定循环是：

1. owner 检查停止文件、run_id 和真实时间截止；读取原 snapshot，禁止 LIFT。
2. `graph.next_command(t_n,n)` 同步返回；owner 再查停止/截止。
3. owner 校验目标形状、有限值，实际调用控制写入；检查 qpos/qvel 没被改写及控制限幅。
4. `graph.commit_written(actual_ctrl,t_n,n)` 独立同步确认；owner 再查停止/截止。
5. 唯一 owner 调用一次 `mj_step`，得到真实 `t_(n+1),n+1`；数值、关节、力、接触、跟踪、闭合检查和逐步轨迹保存照常执行。
6. camera 更新、到期的显示/status 发布照常执行；世界失败在 update 前终止。
7. `graph.update(measured_state,t_(n+1),n+1,actual_ctrl,packet,command_sim_time=t_n)` 同步返回。
8. idle/pacing（如需）之后回到下一循环。

所以可合并的是 **本步末 update 与下一步开头 next_command**，不能将同一旧时间的 next_command 放到其反馈 update 之前。初始 t=0 的 next_command 没有前一 completed-step update；终止/时域末端的 update 又未必有下一条命令。

`ProductionSensorGraph.update` 不只传数据：它推进唯一真实 source stamp、交付反馈和 RGB-D、执行 observe_step、检查异步/规划失败和任务退出。`next_command` 会执行原准入、速度与量化检查，并设置一个必须提交的 `execution.pending`；它不是无副作用查询。

两次调用之间原来存在父端停止/截止和 LIFT 检查，以及可能的 pacing/idle。移除一次通信也移除了一个实际线程调度点；即便逻辑调用数相同，也不能承诺异步回调次序、轨迹选择或位级完整轨迹不变。

## 2. 最小候选的边界

推荐先只准备一个默认关闭、仅隔离 qualified physics/direct-pipe 路径的 `update_then_next` 组件；不同时改线程间隔、CPU 分配、编码器、observer 槽数、模型、控制周期或任何时限。初次组件只回答“相同处理内容少一次往返有无可测收益”，不立即替换完整任务。

将来完整接线的可用边界应严格限定为：

- 当前步已经真实完成且所有原世界检查通过；camera/status/显示的原先位置不变。
- 还有下一物理步；无 idle 等待。若 pace 开启，则在进入 update 前已经落后目标节拍，此时之后真实时间只会前进，原 pace 必然仍不等待。其他情况走原 update，再正常 next_command。
- 起始命令、时域最后 update、需要等待、错误和终止路径保留原分开接口；不为命中 fast path 改 pacing 条件。
- 一次 composite 请求携带原 update 所需公开信息，后继 next 使用相同 t/n。子进程先原 update，再原 next，最多返回一份未提交目标；绝不批量多步、提前 mj_step 或跳过中间反馈。
- owner 只缓存一份与本 run/epoch/源时刻/已完成步数绑定的结果，下一命令位置只允许消费一次；任何状态改变或重复消费都拒绝。实际 ctrl 写、commit_written 及 commit 后停止重查仍留在 owner。

**必须在实现前解决的中间检查问题：** 一次不可中断的 child update→next 请求，无法同时保留“父端收到 update 响应后，亲自决定是否发 next”的原中间屏障。安全的两种取舍如下，不能默默选择：

1. 保留父端中间授权往返：最接近原交接契约，但不能承诺减少一次完整往返，预期收益很小。
2. 显式把同一只读 stop/run_id/host-deadline 和 update-snapshot LIFT 判据，在 child 两个原方法之间执行，父端在发送 composite 前、返回后及实际 commit 后仍检查。只读检查绑定 owner 已核输出目录与同一 host deadline，不能由远端传入任意路径/新截止。这样不放松写入/步进边界，但“检查在哪个进程执行”及异步调度是声明的适配层变更，应先测故障优先级与终止行为。

本分析推荐先测组件，再审第 2 种完整接线；若不能用小改动保存原检查和错误优先级，就不应采用完整 fusion。不能省掉中间判据后仅以“最后还有一次检查”为由称完全等价。

实现最少涉及 graph_process 的组合 wire operation/子阶段回执和 a_physics_worker 的循环接线；默认关闭选项还需现有入口逐字段转发。若需共用只读 guard，应只提取原判据，不顺手重构执行器或控制流程。

## 3. 必须完整保留的契约

- **反馈与 source clock：** 每个已完成物理步恰有一次原 update；source 只由其真实反馈推进。packet allowlist、身份/未来时间拒绝、原像素/标定/时间戳、曝光去重及反馈括接完全保留。packet 原先只编码一次，并不存在可省掉的第二次 RGB-D 编码。
- **原方法顺序：** observe_step 完成以后才生成下一控制，原 `VirtualExecution` pending、step、stamp、速度、SDK 准入与量化检查全部实际运行；不绕开 execution.lock，也不新增覆盖两个方法的大锁阻塞原回调。
- **写入确认：** 父端先写实际 ctrl，检查原边界，再独立发 commit_written 并等待对应确认，随后才允许 mj_step。reference_write_barrier 和 ArmWriteBarrier 仍在原 next/commit 内部执行；只能抑制它们原先允许的同字 SDK 提交，不能合并/省略本机 commit RPC，也不能伪造 write_stamp、pending_complete 或 SDK 回执。
- **错误定位：** wire operation 是 composite，但必须另外记录实际失败子阶段 update/next_command/owner_guard。update 失败不得运行 next。`closure_endpoint_handoff.expected_control_stop` 严格认语义 next_command；不能把整个 composite 都按 next_command 放行。异常类型、消息、traceback、request index 和 t/n 原样保留。
- **部分成功：** update 成功、next 失败须明确记录 update_completed；父端 last_sensor 只能按真实成功 update 更新。response 丢失/超时后失败锁存，不重发 update 或 next；同一 pending 不可复用到下一步。
- **协议：** operation/index/wire_sequence、payload长度、只读输入、单 owner、无异步命令队列保持。旧帧/重复响应、空/多余 raw 和跨 run/时刻/step 的响应拒绝。
- **期限：** 保留现有 30 s host IPC、32 s 无物理进展、original completion 1 μs / 0.5 source s / 30 host s 及外层有限窗口。一个 composite 共享现有 30 s 截止是更紧的组合预算，不得自动扩为 60 s，也不能重置子阶段 deadline。若未来要求两个原 30 s 分别不变，应明确设计和审核，不偷换成无限等待。
- **正常终止：** 初始命令不需要伪造 update；最后反馈仍交付且不额外创建不可消费 pending。闭合 endpoint 的真 next 停止语义保留；禁止抬升。最终封口/资源回收不能为了复用结果清掉未知 pending 或改历史结果。

## 4. 实测暴露了多少可能空间

以下全部是历史运行中真实计时，只是预算证据，不是本候选结果。1530 与 1554 的任务路径/物理步数和结束状态不同，不能直接作 CPU 或线程参数因果对照。

| 指标 | 1530 | 1554 |
| --- | ---: | ---: |
| 已完成物理步 | 109,587 | 124,418 |
| 物理 owner 运行墙钟 | 716.041 s | 816.687 s |
| 纯 mj_step | 8.527 s | 12.694 s |
| update 同步往返平均 | 1.576 ms | 1.796 ms |
| next_command 同步往返平均 | 1.203 ms | 1.122 ms |
| commit_written 同步往返平均 | 0.624 ms | 0.630 ms |
| update 子方法本线程 CPU 合计 | 47.721 s | 70.535 s |
| next 子方法本线程 CPU 合计 | 27.528 s | 39.386 s |
| sensor owner 等待 | 217.998 s | 215.240 s |
| intentional wait | 0 s | 0 s |

parent 的 update 和 next 区间是顺序调用，可以相加得 304.604 s / 363.130 s；它们包含必须执行的算法、回调/锁等待和传输。不能把这全部当作“可消除 IPC”。child operation/response 计时嵌套于 parent 区间，并可能在写响应结束附近有边界重叠；不能再相加，亦不能把父减子的余数直接认作网络、GIL或可节省时间。controller 包含 next/commit，不能再次累计。

可证明的**计数上限**：每个合格 update→next 边界少一对请求响应，三次主同步调用最多减为两次；首步、末步、等待和错误回退要扣除。减少 1/3 请求数不等于提速 1/3。

现有历史计时只能给很松、几乎无决策价值的墙钟上限：假设输入/回调/其他阶段都完全固定，即使不可能地抹掉整个 update+next，最多也只是对应 304.604 s / 363.130 s（42.54% / 44.46% 的该轮 owner 墙钟）。真实候选必须保留其中算法 CPU、sensor等待和锁/回调契约，因此可达收益必然远小于这个理想上限；异步工作量若改变，这个条件上限也不再适用。

已有 reader 缓冲微基准 1541：无竞争 median 反而慢约 0.74%，固定竞争慢约 1.78%，未达原筛选门限。因此单纯少几次 read syscall 没有现成收益证据。fusion 的独立假设是少一次调度/管道同步与一份 envelope/重复 snapshot，不是继续用该失败微基准支持提速。

应测的真实上界和收益：同一组件执行完整三个原方法，使用一模一样的冻结公共输入/目标/回执链，仅改变消息分组，统计合格边界数 F 与 owner 总墙钟差 Δ。只能报告该固定组件内 Δ/F 及分布；用 F_full × Δ/F 外推整任务时必须标作估算。包含原方法的组件结果和空 handler 的纯协议极限分别报告；后者只能用于排除无价值方向，不能当算法加速。

## 5. 有限组件计划（尚未冻结或执行）

先写最小可审候选与精确 inventory，再由 root 启动独立有限对照。本目录不是运行授权/通过记录。建议顺序：

1. 固定传输/owner 事件记录组件，原 direct pipe vs composite，同一公共 packet、t/n 和原控制函数调用；四组 ABBA 配对，每种设置固定 2,000 个已声明逻辑周期，单组失败立即保存并停止该对照，不自动重试。无渲染、预测或完整任务；最多 120 s 外层；使用已绑定 8-CPU 预算和现有角色掩码，单一配对作业，BLAS=1，先实查负载。
2. 正例覆盖普通保持、已验证运动、夹爪变化，以及原 reference/ARM 屏障 fixture；每个周期核 update/next/actual_write/commit/step-observation 的数量和顺序、源时刻、pending/SDK字和值。真实已存输入只能用实际存在的记录；不能重建缺失回调并冒称完整原始 replay。
3. 仅补必要负控：update失败不得next；next失败不得write；停止/截止分别出现在update内、两方法之间、返回后和commit后，不能多写/多步；错误op/index/sequence和晚回复锁存；错step/stamp/actualctrl与重复commit拒绝；真实目标变化/旧SDK证据不能被写屏障抑制；末步及LIFT无新pending；next的闭合预期停止不放行update错误。
4. 逐项真实调用原验证器；Mock owner 事件控制仅证明交接顺序，不能当物理成功。需要 MuJoCo时另冻短实际动力学组件；不得用合成 step 计数当真实 mj_step。
5. 只有组件契约和相同工作量计时均支持继续，才准备一轮隔离完整任务。完整验收保持原标准，另列消息分组、guard执行位置和fallback统计。若只是改变异步回调/计划输入而总墙钟短，不称纯传输收益。

有限定向依赖优先核 `test_graph_process.py`、`test_direct_graph_pipe.py`、`test_graph_ipc_wall_budget.py`、`test_graph_failure_evidence.py` 及对应原 execution/屏障/endpoint fixture；源码涉及 a_physics_worker 时必须覆盖原实际 owner 前缀的晚返回检查测试。旧资格和大回归是否需复验以最后实际 import 集合和改变文件交集决定，不默认重复 246/200/7 或全部接线 61。

## 6. 当前建议

先完成正在运行的 1567，保留此分析为后续候选。若其时钟修复闭合链路成立，再以单独短组件判断 fusion 是否有足够收益。不可跳过中间 owner guard、把闭合停止改成 composite 通用放行，或为了省两条消息减少逐步物理/反馈检查。当前数据支持“同步交接是重要耗时来源”，不支持“主要时间均可通过合并消除”，也不支持将调度等待归因为 GIL。
