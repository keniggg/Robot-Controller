# SIM-VT-ROBUST-06H 技术验收

**首次 2 ms 积分准入为 BLOCKED。本轮全进程零步进要求未达到。** 两个先期构建各成功编译了一次 XML。冻结 MuJoCo 3.2.3 的编译末段在临时 MjData 上执行一次 mj_step，随后释放该数据。两个临时状态各推进 2 ms。台架的正式主状态保持 0 s，正式试次、执行器派发与真实授权均为 0。首轮还有一次失败的 XML 加载，原错误缓冲没有保存。全程未安装库级调用计数器，可证实的实际调用总数为**至少 2 次**。[更正回执](../atomic_preflight/qualification_receipt.json) · [原库反汇编](../atomic_preflight/incident_xml_compiler/TryCompile_objdump.txt) · [MuJoCo 3.2.3 官方源码](https://github.com/google-deepmind/mujoco/blob/3.2.3/src/user/user_model.cc#L3777-L3792)

### 两代构建的证据

| 核验 | 先期 XML 构建 | 最终 MJB 构建 |
|---|---|---|
| 模型装载 | 两个进程成功，留下两次编译器内部积分证据 | 仅接受与冻结哈希匹配的二进制模型，实际装载 0 次 |
| 台架主状态 | 两个进程分别逐位读回 108 槽，FCL 前后全部相同，八路控制参考为第 0 行 | 待取得已登记的 MJB 原件后另行核验 |
| 原生 FCL | 每个构建均核对 85 对距离，最近为 Link1 与固定安装板，104.9000008 mm | 最终 ELF 没有取得新的 FCL 回执 |
| ELF 审计 | 保留曾加载的二进制、原清单和原始零步主状态记录 | 直接 mj_step 调用点分别为 0 和 1，均移除了 XML 编译入口；生产入口闭锁 |

早期脚本只数台架主状态入口，导致原汇总错误地标出全程零步。该汇总和两份原始记录按原字节保留。本轮总计以更正回执为准。06A 留有编译模型 SHA-256，已在版本树及 30 个历史交接 ZIP 的 8,112 个成员中查找，未定位到相应 MJB 字节。已核查的 104.9000008 mm 是冻结姿态下的几何净距；局部域下界 43.4881003 mm 另有证书。两者的适用范围均限于已绑定的场景和误差域。[二进制审计](../release_candidate/native/RELEASE_BINARY_AUDIT.md) · [原生核查与计数更正](../atomic_preflight/原生步前核查与计数更正.md)

### 父子握手、截止与崩溃

父端核验 PREPARED 后返回绑定试次、双方进程、状态、85 对 FCL 及票据摘要的 ACK。最终入口再与父端往返，一把事务锁覆盖最终确认、持久预算和调用点。候选使用同一主机单调时钟判定 350 ms 软件截止，使用 UTC 判定票据失效时刻。正常软件替身中，父 ACK 距准备完成 4.697 ms。8 个跨语言通道用例将与正预算 ELF 相同的 channel.o 链接到无 MuJoCo 依赖的小程序，实测无确认、摘要错误、截止相等和过期的拒绝分支。Linux 进程回收与普通调度的最坏时限另行记账，原生实际提交耗时尚无测量。[握手](../parent_child_handshake/PARENT_CHILD_HANDSHAKE.md) · [时钟](../final_deadline/FINAL_DEADLINE_GATE.json) · [通道实测](../fault_injection/native_wire/results.json)

软件见证进程绑定预留、父端 ACK、进入与返回、STOP、后验包及进程退出。完整路径签 7 个事件。缺少完整返回证据时，保留 OUTCOME_UNKNOWN，永久关闭对应试次。同机软件实验验证了本地台账回滚、替换和删除后的拒绝。整台虚拟机与见证一同回滚仍需机外见证、持久登记和运行实例隔离。原生调用中途崩溃的远端独立观测仍待验证。[见证契约](../independent_observer/INDEPENDENT_OBSERVER_CONTRACT.md) · [崩溃回执](../crash_protection/CRASH_NO_RETRY_AUDIT.md)

### 测试、签名与外部复核

| 检查 | 本轮结果及分母 |
|---|---|
| 06G 软件回归 | 153/153，事务 55、独立审计与 STOP/HOLD 79、父进程 9、C++ 锁 10 |
| 06F 原断言 | 数值重新计算 20/20，针对封存软件结果回放 25/25 |
| 06H 握手和故障 | 正式首批 49/52 到达目标分支；3 例触发更早的 350 ms 闭锁。用新的软件身份补测 3/3，共 55 次执行覆盖 52 个不同目标用例 |
| 见证与签名 | 见证资格用例 25/25，C++/Python 通道 8/8，候选签名负对照 4/4 |
| 开发回执 | v1 的四项回滚用例在见证注册表之前已被拒绝。终验采用 v2 注册表的实际拒绝，不重复计入开发运行 |

独立候选签名进程逐项复核了 76 个成员、19 项外部依赖和两个 ELF。发布清单 SHA-256 为 `564b5b76f98c0f69cb62e6c6862a69ecc10c5e13869f3592d4d5aea2c2f2ff7a`。两把公钥分别用于候选发布和软件见证。签名进程已退出，未导出私钥。Windows 06G 包外层 213 项、内层 211 项哈希通过；其中 193 项与 Ubuntu 父证据一致。Windows 记录的生产公钥字段为 null，包内唯一公钥用于 06G 的 NORMAL 替身试次。[来源核验](../audit/windows_input_receipt.json) · [独立签名回执](../trust_anchor/EXTERNAL_RELEASE_REVIEW.json) · [35 项要求及其证据](../fault_injection/handshake/required_35.csv)

冻结身份、32 叶的全域上界 0.03113479698499538、半径 0.03125 及 247/493/986 份前缀证据保持可追溯。它们可以纳入后续复核。正式首次积分申请暂缓，方法 B 运动为 0，正式 M0–M6 保持 HOLD。[首次积分审查](../admission/FIRST_STEP_FINAL_APPLICATION.md) · [验收矩阵](../admission/最终准入矩阵.csv) · [最终决策](../admission/decision.json)
