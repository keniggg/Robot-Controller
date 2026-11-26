# 06H 独立软件见证契约

父进程连接替身见证服务后，交出专用工作进程套接字的接收端。见证服务保留独立台账。预留消耗 trial、nonce、票据摘要和边标识，工作进程在父进程绑定 PID 后取得独立签名的预留回执。父、子及见证进程通过本机 Unix SOCK_SEQPACKET 传送记录；见证验证内核逐消息 SCM_CREDENTIALS，子进程的 PPid 与 pidfd 绑定到具体实例。时序使用同一主机 CLOCK_MONOTONIC。服务保存并核验以下七个见证事件。

|事件|来源|见证量|
|---|---|---|
|PREPARED|工作进程|锁定108槽状态、85对几何表及时间|
|PARENT_ACKED|父进程独立通道|已核对的状态和几何摘要、确认时间|
|NATIVE_STEP_ENTERED|替身工作进程|单次替身入口、最终核验时间及票据验证时间|
|STEP_RETURNED|替身工作进程|唯一替身返回时间|
|STOP_LATCHED|替身工作进程|锁存时刻，禁止自动续步|
|POST_AUDITED|替身工作进程|前后状态、85对、队列、参考和停止记录的整体摘要|
|OS_WAIT_STATUS|父进程|父端 waitpid/子进程退出码，见证独立 poll 同一内核 pidfd 验证已经退出|

每条消息另存见证方收到时的单调墙钟、内核发送 PID、前一条摘要和本条摘要。完整链、采集包及全部数值的哈希写入 TEST 域最终签名。冻结模型源、票据和场景身份通过 reservation.json 与 attestation.json 关联。末态封包完成前异常会永久关闭；残缺事件只能得到 OUTCOME_UNKNOWN。事件中的 NATIVE_STEP_ENTERED 是统一协议的事件名，签名的 SOFTWARE_SUBSTITUTE 域报告原生调用数0。

verify.py 离线复算前后 108 个 binary64 槽，核对0至2 ms的合成时间，8路位置/速度/参考、左右指偏移、冻结关节包络、24维精确二次型及85对几何身份与净距；仅有工作进程的输出无法形成最终签名。几何值和后继字节来自软件替身。每个表分别绑定步前或步后数据包，不能视作本轮真实积分后的几何测量。没有持续保持时间或动力制动实测。

本机替身台账独立于执行器账本，预留文件排他创建并 fsync。旧授权、执行器账本的删除/替换、丢失登记标记和不完整的预留都封闭。整台 VM 快照同时回滚本机见证盘和签名进程时，本机不能证明此前是否已执行。正式环境须提供跨回滚故障域的持久见证、固定认证公钥和独立运维收据，本轮未部署。软件client的NATIVE接线只访问预配置的系统公钥与正式外部见证socket；缺失时拒绝，测试签名进程拒签NATIVE域。

每个成功试例的 witness 目录含 reservation.json、events.jsonl、packet.json 及 attestation.json。Windows 离线复核程序为 independent_observer/verify.py，传入证据目录、--freeze、--pub 和 --expected-public-sha256。公钥指纹见 trust_anchor/TRUST_ANCHOR_AUDIT.md。失败例的 failure.json 保存已经见到的事件和最后摘要。
