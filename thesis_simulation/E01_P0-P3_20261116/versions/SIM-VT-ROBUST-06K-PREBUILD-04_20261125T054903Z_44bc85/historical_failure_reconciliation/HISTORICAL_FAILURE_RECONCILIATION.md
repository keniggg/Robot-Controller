# PREBUILD-03 历史故障对账

**结论。** 个案 19 有三次不同的软件故障注入记录。首试的测试结果确为失败，注入先触发了本地完整性检查，未检验写入失败。随后两次将文件大小软限额设为零，实际观察到操作系统返回 EFBIG。三次均保留初始 REQUEST，预算预留未获确认，重开同一试次被拒绝。正式构建预算一直为零。

| 运行与父进程 PID | 第 2 号意图对象 | 预留时实际返回 | 既定测试结果 | 原始回执 SHA-256 |
|---|---|---|---|---|
| evidence01 / 61254 | 同路径空目录 | LOCAL_INTENT_LENGTH_MISMATCH | false | a3770ab55e040a009b1ef4e80f7e79fe93823a1c79ff2c2008ac2ed34c62615d |
| evidence02 / 61614 | 0 字节普通文件 | OSError 27 / File too large | true | d5c6f0c0d5d43e5c7e05c2ae7192985934d60e2bb872e8d00a4f152560a532e2 |
| sealed / 61634 | 0 字节普通文件 | OSError 27 / File too large | true | 695c8e1bd761b24c509f9bc3c03823d06e73a88fbaca2e3092438b214286dd59 |

**首试代码位置。** 封存的 `persistent_ledger/transaction.py:103` 在创建下一条意图前运行 `reconcile`。第 40–41 行把匹配 `*.intent.json` 的目录也计入数量。磁盘上保留的第 2 号意图路径是一个空目录，初始 REQUEST 已签收。此时两条匹配路径和一条见证事件的数量不等，触发记录的异常，先于第 105 行的意图写入。首试留下了早期完整性拒绝的证据，预定的写入故障尚未覆盖。首试驱动逐次快照未封存，代码位置指向最终仍可核验的同名实现。

**修复差异。** 最终驱动 `persistent_ledger/test_transactions.py:68–70` 在已提交 REQUEST 后忽略 SIGXFSZ，并将 RLIMIT_FSIZE 的软限额降至 0。第 85–90 行调用相同的预算预留，随后恢复原限额和信号处理。`transaction.py:16–18` 排他创建文件并写入、冲刷、同步。文件成功创建且为零字节，两个补测回执均返回 EFBIG。归档未包含系统调用跟踪，不能细分缓冲写、冲刷、同步中哪一步最先返回。第 67 行的目录冲突注释沿用旧方案，与最终运行语句脱节。`persistent_ledger/summarize.py:9–12` 明确记载了替换注入方式。

**输入与判据。** 三次初始请求的 312 个字节逐字节相同，SHA-256 为 `ff23b980069e9526c371515b1b939e789e8355fb48958b76ca81286901591d4c`。request_id、trial_id、nonce、替身预算以及尝试的 BUDGET_RESERVED 相同。故障注入、进程身份、运行目录、时刻和替身见证公钥有区别。逐次回执的预期文本均为 `no ACK; permanent lock`。最终驱动第 96–100 行实际要求出现 `File too large`，预算预留未获确认且重开失败。没有发现改写历史回执或放宽发布判据来制造通过的证据。早期驱动的精确异常匹配表达式未单独封存，无法证明判定代码逐字节恒定。

**最终源码及运行链。** 最终驱动 SHA-256 为 `79bd80e400646c7e0b1fcbd78a7c44a8bfceb35c79158fafbc42fffdf644c9cc`，事务实现为 `9bbc7dca8d0c8fb60044b91cf8a86ea87095c526777d80db533b83b094f8ad96`。见证协议、服务、汇总器及历史注释脚本的完整摘要在 `CASE_19_EVIDENCE.json`。三次回执均显示只有 REQUEST 获确认、`automatic_retry=false`、`pending=BUDGET_RESERVED` 及重开得到 DUPLICATE_TRIAL_OR_PARTIAL。三份原 SQLite 中各有两条替身域签名事件 REQUEST → CRASH；以各自公钥逐条复核事件摘要、签名和前序摘要。对外部独立见证的身份，此类替身公钥不提供证据。

**原件保留与覆盖。** 首试失败回执在父 SSD、其根 SHA256SUMS 及 Windows 完整包中均可回查。父 CHAT_REVIEW 精简包未包含首试回执。首试空目录未被两个 ZIP 的普通文件清单收入，通过父 SSD 的 lstat 直接分辨。父目录 2,171 个普通文件已核查，其中 2,161 个列于根清单，8 个列于交接清单，另有两份清单本身。完整 ZIP 的 2,163 项和小包的 119 项均重新读取并核对长度、CRC、SHA-256 及成员清单；合计 4,453 条文件或成员检查记录。

**其他故障。** 已回查四个生产结果索引的 43 个最终故障编号。1,397 个扩展名为 JSON 的父文件中，只有两份预期的零字节意图文件不可解析。在含 expected 或 observed 及布尔 pass 的 264 处记录中查得两处 false，均为同一首试的回执及索引。未发现其他具有此类已登记先失败后覆盖的个案。17、18、35 的 OUTCOME_UNKNOWN、20/21 的完整性拒绝、22 的管道断开、23 的无效签名均是预期拒绝。36 号在双存储一同回滚时可再次预留，是已记录的机外见证缺口；其软件测试通过只证明此现象被再现。封存聚合器 `fault_injection/aggregate.py:13–22` 只接受所选四个最终索引中的通过结果，因此 43/43 不能替代这次原始历史检查。未落盘结果和早期脚本快照不在本次可证明范围内。

**复核资料。** `FAULT_EVIDENCE_INDEX.csv` 收录 43 个最终编号与个案 19 的三次记录。sealed 与最终索引引用同一回执，不能重复计数。`PARENT_ARCHIVE_MEMBER_CHECKS.csv` 列全部文件和 ZIP 成员。`CASE_19_EVIDENCE.json` 保存意图对象类型、签名事件摘要、PID、时钟与原件 SHA。`HISTORICAL_AUDIT_RECEIPT.json` 保存检查计数和归档哈希。可用 `python3 -B audit_parent.py 父版本目录 新的结果目录` 重做只读核查，输出应为新目录。此次未执行父版测试、模型操作或积分。
