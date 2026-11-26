# MuJoCo 3.2.3 的控制参考、状态恢复与积分

本次核查固定在官方 3.2.3 标签对应的提交 `476599f8b6175ef5a3040c47ebb3cd99a83c5365`。归档的 11 份上游文件逐一匹配该提交的 Git blob。原 Robot-Controller 运行环境中的三份头文件与发布源码逐字节相同，已安装动态库 SHA-256 为 `78f5455cbcbc2b4c1452f09a096aaa1d79893d63bbeb0bad93f610ddde19d264`。核对了本地 ELF 导出符号与 setter 的反汇编。这个来源等级支持同版本 API 和本地 ABI 的对照，尚无编译链逐字节复现证明。[核验回执](../api_audit/api_receipt.json) · [原文行号与 SHA](../api_audit/source_evidence.csv) · [官方固定提交](https://github.com/google-deepmind/mujoco/tree/476599f8b6175ef5a3040c47ebb3cd99a83c5365)

| 问题 | 源码与本模型给出的答案 |
|---|---|
| 1. 完整积分状态为什么包括 CTRL？ | mjdata.h 第 45–50 行将物理状态、用户输入和求解初值纳入积分状态。后续计算的执行器力会读取用户输入。即使位置、速度完全相同，两套参考也可能产生不同的下一步加速度。 |
| 2. CTRL 的具体含义？ | 位掩码为 32。engine_support.c 第 102–149 行将其长度映射为 nu、指针映射为 d->ctrl。在这份模型中有八个位置伺服输入，六个用 rad，两个用 m。激活状态 act 的长度为 0。力、广义力与位置参考是不同字段。 |
| 3. 恢复写入会派发硬件命令吗？ | engine_support.c 第 206–233 行枚举选中字段，复制到 mjData；eq_active 做类型转换。这个 setter 没有执行器计算、控制回调、ROS 或串口派发。隔离实例中的本地参考写入仍须明确记账。 |
| 4. 写入后会自动运动吗？ | setter 返回时不会积分，也不调用 forward。冻结模型的执行器计算从 ctrl 拷贝出局部输入，应用位置伺服、阻尼和力限幅。只有后续执行动力学/积分才会产生相应反馈。C 方案下，零参考也可产生非零伺服力。 |
| 5. forward 会改变什么？ | mj_forwardSkip 先调用位置与速度计算；若已设控制回调且未禁用驱动，则调用该回调。随后调用 mj_fwdActuation、mj_fwdAcceleration、mj_fwdConstraint。约束解算会写回 qacc_warmstart。几何接触可由位形复算，求解反力和加速度还取决于输入。 |
| 6. forward 会推进时间吗？ | 正常冻结模型、无回调副作用时不会。engine_forward.c 第 1058–1061 行的前向入口没有调用积分器。第 1065–1095 行的 mj_step 才根据 integrator 分派，本模型为 implicitfast；mj_advance 第 745、748 行分别推进位形和时间。 |
| 7. 三种事件怎么计数？ | 记录选中 CTRL 的 setter 调用次数、触及的标量槽数、对外目标派发次数、积分步数及前后仿真时钟。一次整包载入可产生 1 次参考恢复、8 个标量写入，同时外部派发和积分均为 0。建新 MjData 时库的默认清零也区别于载入归档参考。 |
| 8. 历史 worker 为什么整包载入？ | obspose_worker.py 第 92–139 行在源时钟和同一模型下恢复并逐位比较全部 146 项，单次 forward 后检查变化仅在 warmstart，按需只重施该字段。其目的在于从同一数值初态衔接后续运行。后面的轨迹派发和步进入口不用于本轮。 |
| 9. 与旧零 CTRL 写入约束是否相容？ | 新实例 CTRL 默认全零，源向量 44–51 号八槽均非零。因此仅保留零写入无法逐位恢复这个源。条件若改为允许隔离实例恢复原参考、保持零下发零积分，源码支持完整恢复；本轮没有授予或执行这项更改。 |

位置伺服的具体链路为 OneActuator 将 kp 配置到固定增益，将 −kp 和 −kv 配置到长度及速度偏置。对于本模型的直接关节传动和无激活状态，限幅前的力遵循 `kp × (ctrl − length) − kv × velocity`。模型还设置了命令范围、执行器力范围和关节力限。只有把原输入和求解条件一起恢复，才有依据比较封存步的动态派生量。[位置伺服解析](https://github.com/google-deepmind/mujoco/blob/476599f8b6175ef5a3040c47ebb3cd99a83c5365/src/xml/xml_native_reader.cc#L2189-L2241) · [执行器与前向计算](https://github.com/google-deepmind/mujoco/blob/476599f8b6175ef5a3040c47ebb3cd99a83c5365/src/engine/engine_forward.c#L269-L499) · [本模型八路参数](../api_audit/api_receipt.json)

恢复后应先立即读取 146 项作位级比对，再进行零步进 forward 诊断。若该诊断改变 warmstart，分别留下“导入后”“forward 后”及“仅重施历史 warmstart 后”的向量或哈希。重施求解初值本身不会重算其他派生量。本轮只读历史三阶段回执。[历史向量语义](../state_semantics/146_components.csv) · [状态 API 官方实现](https://github.com/google-deepmind/mujoco/blob/476599f8b6175ef5a3040c47ebb3cd99a83c5365/src/engine/engine_support.c#L155-L233)
