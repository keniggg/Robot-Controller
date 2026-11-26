# 独立进程见证

父监督器通过专用匿名管道连接单独启动的 Python 解释器。observer 启动独立会话，不导入构建器、模型、执行接口或网络服务。它从内核获取父 PID、boot_id 和 /proc 的 start_ticks，绑定到该连接。每个事务创建一个测试域的临时 Ed25519 私钥；私钥没有写盘。公钥和进程身份经启动管道返回，调用方用 Popen 实际 PID 独立对账。相同 UID 和同一 guest 的权限边界仅满足软件测试。

事件包括 REQUEST、BUDGET_RESERVED、PREPARED、PARENT_ACK、FINAL_CHECK、GRANT、COUNTER_ARMED、STEP_ENTRY、STEP_RETURN、COMPLETED、EXIT；FAULT、TIMEOUT 或 CRASH 为拒绝分支。每次记录同时对应一行实际 SQLite 持久写入。写入按主键 trial/seq 排序，唯一声明在同事务内提交。签名序列把 previous_event_hash、UTC 无关的单调时间、签署者和被观察进程绑定。各事件的 monotonic_ns 属于本机 CLOCK_MONOTONIC 域；跨 VM 的时间值没有直接可比性。

收到事件时，父端先持久化意向；observer 完成 SQLite FULL COMMIT 后才写回签名确认；父端验证并 fsync committed 文件之后才返回给业务调用方。独立 observer 可在父进程突然退出、管道 EOF 时直接写 CRASH。最新事件为 STEP_ENTRY 且没有相同编号的 STEP_RETURN 时，记录 OUTCOME_UNKNOWN。observer 自身被终止时不能替自己签发退出，父端记录失联并闭锁。缺失末尾记录在回放时视为尚未完成。

本机验证涵盖进程失败、两份本地存储进度不同、签名损坏和并发争用。子进程无法从应用管道恢复断开的许可。持有同一 guest 管理权的主体仍能同时恢复两个存储。机外服务及正式审批公钥状态为 UNBOUND。

`witness/offguest.py` 为读取外部签名响应的验证接口，要求独立固定公钥指纹、服务和账本身份、外部新鲜 challenge、预期单调序列、前端已绑定链头、外部启动代次与有效期。缺少外部材料时闭锁。一个正确的签名仅证明该响应的签名与契约，无法证明真实服务已经独立部署。首次正式构建还需要部署并核实远端不可回滚存储、身份密钥保管、新鲜 challenge 来源和恢复账本。
