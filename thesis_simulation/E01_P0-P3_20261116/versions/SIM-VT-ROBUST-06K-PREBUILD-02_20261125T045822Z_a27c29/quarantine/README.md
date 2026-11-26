# 构建后输出保管接口

只有独立获准且计数收口的构建结束后，监督方才可提交输出。它先确认已关闭构建进程、独占输出且没有活动写者，在见证端保存构建 ID、退出与预算账本及输出声明摘要。接收端通过另一条可信通道获得声明 SHA-256。就地从待接收文件计算的摘要不能单独证明其发布来源。

在 Linux 使用 `python3 -B quarantine/verify_output.py --quarantine DIR --attempt PRIVATE_NEW_DIR --claim CLAIM.json --expected-claim-sha256 HEX`。固定源文件名为 `quarantine.mjb`。声明采用 `06K/closed-output/v1`，包含本申请编号、源配方、新构建 ID、`scope=POST_BUILD_CUSTODY_ONLY`、`name`、`sha256`、`directory_identity`（dev、ino）及 `file_identity`（dev、ino、size、mtime_ns、ctime_ns、nlink）。固定目录与独立尝试目录由监督方私有。声明的摘要与来源需独立固定。

程序独占创建尝试目录，保留原始声明与预留，按目录 FD 无跟随打开源文件，验证读取前后的文件身份及同名目录项。它复制到 `received.bytes`、持久化，并重读该副本核验长度和摘要。完整 `BYTE_CUSTODY_VERIFIED` 回执仅证明输出字节交接。中断留下的预留或不完整回执属于 `OUTCOME_UNKNOWN`，同一尝试目录拒绝再用；跨目录、跨主机的预算消费由独立构建账本约束。测试使用无模型载荷，未创建 MJB。
