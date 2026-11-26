# 一次性构建与临时积分预算的事务边界

`persistent_ledger.transaction.FixtureTransaction` 只接受本机软件替身工作流。每次预留置于 PREBUILD03/SOFTWARE_FIXTURE/OBSERVER/v1 签名域。该模块没有 XML、MuJoCo、执行器、正式票据和网络调用入口。正式预算为零。父监督器负责核定授权、资源、SDK、真实进程和计数器身份；本模块仅实现已核定软件事件的持久化。

|次序|事务和实际写入|确认条件|
|---|---|---|
|1|父端建立带请求、trial、nonce、bindings 的事务，同一 trial 原子创建本地目录。独立 observer 以 SQLite BEGIN IMMEDIATE 登记 request/trial/nonce 的唯一索引。|首个 REQUEST 持久化；同一封存库拒绝三个键任一重复。已创建但中断的本地目录也拒绝复用。|
|2|BUDGET_RESERVED 消耗一次软件构建尝试。|报告成功须满足本地 intent 的文件及目录 fsync、独立 observer 的 SQLite FULL COMMIT、签名链校验、随后本地 committed 的文件及目录 fsync。|
|3|PREPARED → PARENT_ACK → FINAL_CHECK → GRANT → COUNTER_ARMED。|前序、本机父进程启动身份、签名和双方台账头按次核对。子进程真实身份和截止时间由父监督器绑定；测试可用 SO_PEERCRED 从 Unix 连接读取子端 PID 并核对 boot_id/start_ticks。|
|4|冻结原生计数器确认临时对象与调用点后，父端以 STEP_ENTRY 单独锁存临时一份；STEP_RETURN 关联同一 reservation_id。|调用方必须等待持久化确认并再次核对本身截止。该事件记录可放行的软件边缘，在原生计数器没有实际进入证明时，不能认定实际执行次数。|
|5|COMPLETED → EXIT。|按此前收到的实际返回及阶段验收，由父端决定是否发送完成。重复发送、越序、错误 reservation_id 被拒。|

双端是两个有持久化顺序的事务。任一端提交后另一端失败，有可能出现单边记录，调用方不会收到合格 ACK。遇到写入、监听、签名或重对账失败即断开，既有唯一键保留，禁止重试。两份数据库同处一台虚拟机；同一快照可同时回卷两个存储，见故障36。真正机外的一次性保证需要外部单调持久登记和独立信任根。

运行实际软件用例使用 `python3 -B persistent_ledger/test_transactions.py --label <新标签>`，须在新的研究工作副本执行。标签已存在会拒绝覆写。
