# Windows 手动交接与复核

将完整 ZIP 解压到短路径，在解压根目录打开 reports/SIM-VT-ROBUST-03A_中文总报告.md。CHAT_REVIEW 小包提供总报告、证据摘要和图，供会话审阅。两个包各自的 PACKAGE_SHA256SUMS 列出包内项目。原始来源、核验脚本、数据、上游许可证和逐文件哈希保存在完整包；state_semantics/upstream 还保存了已核对外部哈希的 ROBUST-03 完整手动交接包。

在 PowerShell 中可用 `Get-FileHash -Algorithm SHA256 -LiteralPath '实际ZIP路径'` 核对外部 .sha256。完整包内的 SHA256SUMS 核验本轮文件。交付目录中的双包独立解压回执记录两份 ZIP 各自的内容校验。

**数据复算顺序**。按 state_semantics/sources.csv 核对父归档，使用 state_semantics/reproduce.py 复算原向量和历史轨迹字段，再核对 api_audit/source_evidence.csv 与随附固定版本源码。双指几何条件在 finger_certificate/summary.json，独立误差样点与实际 FCL 回执在 finger_certificate/native_static_run。读取配对表并执行 finger_certificate/score_samples.py 可生成样点统计，figures/plot_evidence.py 重建 PNG 和 PDF。复算时应在具有相同输入结构、新建且空的输出目录进行。带绝对父路径的原生工具需原 Linux 平台及冻结依赖。

**统计口径**。state_semantics、restore_design 及 finger_certificate/summary.json 各自的零调用计数只对相应脚本成立。整轮计数以 results/zero_motion_receipt.json 为准。两端静态查询不产生独立物理源组。restore_design/reviewed_restore.py 是尚未得到执行许可的方案，不属于本轮复算步骤。
