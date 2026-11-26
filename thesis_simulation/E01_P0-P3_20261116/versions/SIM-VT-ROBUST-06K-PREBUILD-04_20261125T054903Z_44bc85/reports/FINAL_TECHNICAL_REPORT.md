# SIM-VT-ROBUST-06K-PREBUILD-04 技术验收

**构建资格为 BUILD_BLOCKED_NO_APPROVAL。** 申请 `06K-ba3d6e-build-01` 的独立审批回执为 NOT_FOUND。正式构建预算和真实 TryCompile 预算均为 0，正式审批信任根与快照外见证均为 UNBOUND。原执行锁实际返回退出码 77。审查结果和零执行边界分别见 [准入回执](../admission/GATE_RECEIPT.json) 与 [本版执行计数](../audit/SCOPE.json)。

## 这次实际解决了什么

在同一 Ubuntu 来宾中，把见证账本、父端账本和观察者账本放在可分别控制的测试存储上。首次预留后，观察者与父端分别提交，两个进程退出。测试同时恢复两份本地旧副本，以新 PID 和原 trial、nonce 再申请，见证返回 `REMOTE_DENY:USED_REQUEST_ID`。服务数据库读回仅有 1 条已消费预留。恢复已提交的见证备份到新目录并重启新服务实例，同一请求也被拒绝。受保护的事实是**已在保留账本里持久化的一次预留**。若整个来宾及本机见证一同退回旧副本，或请求从未到达见证，现有本机证据无法证明独立存储保留过该事实。[回滚时间线](../anti_rollback/ROLLBACK_TIMELINE.csv) · [灾备及拒绝测试](../off_guest_witness/OFF_GUEST_WITNESS_TESTS.csv)

见证为每条挑战和确认生成新随机数，校验使用域、事务身份、有效期、账本代次、前序摘要及单调序号；并发事务推进账本时须验证完整的签名延续链。签名预留持久化在前，本地事务提交在后。已预留而父端异常退出时保留消费记录及“结果未知”，同事务禁止自动重试。机外服务、审批人的独立身份、可信公钥分发和服务灾备边界需要外部部署与核验。[见证协议](../off_guest_witness/OFF_GUEST_WITNESS_PROTOCOL.md) · [签名域](../trust_domains/TRUST_DOMAIN_SEPARATION.md)

## 故障证据及归档修正

| 新增资格检查 | 通过/总数 | 核验对象 |
|---|---:|---|
| 见证事务、回滚和灾备 | 24/24 | 隔离进程、并发争用、已用标识、签名、新鲜性、服务失联与账本连续性 |
| 父子监督与计数 | 13/13 | 含预留后真实测试进程退出、旧 ACK/GRANT、观察者失联、替身已进入但无返回 |
| 签名域与正式只读审阅 | 18/18 | 含正对照、缺回执、跨域、吊销、过期和摘要不符 |
| **合计** | **55/55** | 部分条件在组件层和集成层分别验证。数字包含正对照，仅表示软件用例数 |

20 项要求至原始输出的对应关系见 [事务完整性表](../fault_injection/TRANSACTION_REQUIREMENTS.csv)。同一用例的摘要、图和补做的验签均未增加分母。PREBUILD-03 的 43 项未整套重跑。

父版 case 19 首次的第二条意图路径为目录，完整性检查提前拒绝；随后两次使用零文件大小软限额触发 EFBIG。三次的 312 字节请求和预期文字相同，三次均没有预留确认。首试驱动的逐次源码没有封存，无法逐字比较当时的断言。失败原件和最终驱动哈希均可回查。PREBUILD-04 首次集成报告器还出现过拒绝码前缀比较错误和异常退出字段缺失；保留了该轮原件，验收汇总采用实际协议码及签名账本。首次正常链和早期回滚仅记录见证公钥指纹；另存的公开密钥复验是新的软件记录，不能用来补签早期数据。[历史对账](../historical_failure_reconciliation/HISTORICAL_FAILURE_RECONCILIATION.md) · [本轮报告器记录](../integration/qualification/initial_harness_status.json) · [回滚验签说明](../anti_rollback/SIGNATURE_REPLAY_NOTES.md)

## 父子链、SDK 与正式阻断

正常无模型对照可对账 17 个主要阶段、11 条本地签名事件和两次子端签名检查。计数器观测到替身函数一次进入、一次正常返回。身份核验和 challenge 时尚无预留序号；账本提交后才产生序号 1，时间线将当时已知值和事后关联值分别保存。另一次公开材料复验按存盘公钥离线验证了 1 条挑战、1 条预留、14 条独立确认及 11 条本地签名。[独立签名回执](../integration/normal_public_recheck/public_signature_recheck.json)

接收、签名、落盘和退出的主机时钟仅描述此次软件运行。[父子时序](../integration/accepted_timeline.csv) · [本机观察者](../observer/LOCAL_OBSERVER.json)

冻结 MuJoCo 3.2.3 二进制的 17 个函数入口与 6 处调用或返回位置和父版登记一致。本轮只读反汇编与源码。分阶段步进、积分内核、回调和插件引入额外入口和间接分派；最终正预算 worker 的真实映射、临时数据和完整返回仍缺验证。父版的 23 个无模型停点零命中保留原作用域。[入口逐项表](../sdk_coverage/INTEGRATOR_ENTRYPOINT_AUDIT.csv) · [覆盖缺项](../sdk_coverage/UNMONITORED_PATH_ANALYSIS.md)

12 项矩阵中，本机软件范围 PASS 3 项、PARTIAL 4 项、BLOCKED 2 项、UNBOUND 2 项、NOT_TESTED 1 项。生产见证需处于来宾快照之外，具有独立保管的公钥、持久序号和恢复控制；正式审批还缺签发者、独立公钥指纹及有效回执。即便补交一份回执，最终构建的实际计数覆盖和机外部署仍需分别验证。完整缺项见 [准入矩阵](../admission/MATRIX.csv)。

全程 XML 加载、XML 编译、真实 TryCompile、实际 mj_step、新 MJB、正式积分和物理试次、运动、执行器派发、硬件、RGB-D、YOLO 与正式授权均为 0。正式 M0–M6 继续 HOLD。
