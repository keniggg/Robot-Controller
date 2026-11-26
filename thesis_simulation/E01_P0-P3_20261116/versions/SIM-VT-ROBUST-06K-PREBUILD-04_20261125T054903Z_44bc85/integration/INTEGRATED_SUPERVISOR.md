# 一次性构建预算监督链的无模型集成

**结果为本机独立进程软件验证通过。** 04 适配器复用 03 的父端、严格双阶段子侧签名校验、GDB 计数器、持久台账、独立观察进程和执行闭锁，加入外部协议的 challenge、reserve 与 confirm。服务位于同一 Ubuntu 来宾，真实机外见证和生产信任均为 UNBOUND。独立构建回执状态为 NOT_FOUND，有效正式预算为 0。

1. 父端先核对测试域回执、XML 与配方字节、工具链、冻结 SDK 摘要、CPU、浮点环境和实际无模型子进程。正式审批接口同时在零预算状态运行。
2. 受控子程序已启动但停在 READY，父端据真实宿主 PID、启动时钟、命名空间和程序摘要绑定 request_id、trial_id、nonce、build_id、SDK 及快照标识。先取得服务新鲜 challenge，再取已持久提交的服务签名预留。随后才创建本地 REQUEST 和 BUDGET_RESERVED。
3. 所有本地签名事件携带相同的外部账本身份、启动代次、预留序号与哈希。每项非故障提交前重新向服务发送新鲜确认。父端与独立观察进程核验 PREPARED、PARENT_ACK、FINAL_CHECK、GRANT 和 COUNTER_ARMED。子侧在两处实际停点验证签名，并检查同一事务上下文与截止。
4. 正常样本的替身函数体收到 1 次预留、1 次真实替身返回、2 次子侧签名验证。命名为 NO_MODEL_FIXTURE_ENTRY_GATE 的事件对应可观测的软件入口准备，实际模型构建入口调用数始终为 0。STOP 后独立核对外部预留和本地链末端，最终写入 COMPLETED 和 EXIT。回执含 11 条本地签名事件，17 个可对账的主要阶段。
5. 进程入口后没有正常返回时保留 OUTCOME_UNKNOWN、原有预算与无自动重试。真实父端在服务已提交、本地交易尚未创建的边界异常退出时，外部预留保持 1；新进程复核同一身份得到 REMOTE_DENY:USED_REQUEST_ID。这个样本的服务仍然在同一来宾。

[完整时间线](accepted_timeline.csv) 区分事件当时已知的外部序号与事后按身份关联的预留序号。早于预留的阶段保留空值。所有可用位置的源代码和历史二进制身份见 [父版来源](used_parent_files.json)。

### 故障证据

P17–P29 共 13 个新增集成负例与一个独立正常对照。13 项均达到所登记的状态和预算标准。P23/P24 使用另一条已完成试次的真实软件签名 ACK 和 GRANT，被当前子侧的进程或计数器绑定拒绝。P19 改变测试观察者的固定公钥绑定；P20、P21 分别改变待核对的父进程身份信息与运行映射基准，二者在刷新真实证据时拒绝。P22 实际终止本轮观察子进程；P28 重启本轮回环测试服务；P25 和 P26 各有 1 次签名的入口预留、0 次签名的正常返回，均为 OUTCOME_UNKNOWN。[逐项回执](tests.json)

首次测试执行中，驱动按裸拒绝码比较，而实际协议包含 REMOTE_DENY: 前缀。随后一个中断案例缺少正常退出才会输出的子侧字段，首次报告器中止。原执行结果和驱动保存在 qualification 中；最终核验按准确协议码及签名预留/返回账本复算，缺失的原生退出计数保留为空。输入语义、预算和预期拒绝行为保持原登记。正常对照仅运行并计入一次验收样本。[首次报告器记录](qualification/initial_harness_status.json)

### 公开签名证据的独立复核

最初正常工况与13个故障组保存了服务签名和公钥指纹，当时未同时留存对应原始服务公钥。该批历史服务已退出，离线独立验签的缺项保留。另以一条新鲜无模型正常事务专门复验材料完整性，试次身份另立，不增加故障数或物理试次数。新工况保留纯公开服务 pin、独立观察者公钥和每次请求与响应正文，不含私钥或传输凭据。

桌面端安装 Python 和 cryptography 后，可离线运行 `python integration/recheck_public_evidence.py integration/normal_public_recheck`。该工况通过 1 条 challenge、1 条 reservation、14 条不同新鲜 challenge 的 HEAD 响应及 11 条本地事件签名核验。逐一校验身份、接收时有效期、账本头、两套本地持久记录和 STEP_ENTRY / STEP_RETURN 关联。真实机外见证仍为 UNBOUND。[公开服务 pin](normal_public_recheck/client/service_public_pin.json) [逐条复核结果](normal_public_recheck/public_signature_recheck.json)
