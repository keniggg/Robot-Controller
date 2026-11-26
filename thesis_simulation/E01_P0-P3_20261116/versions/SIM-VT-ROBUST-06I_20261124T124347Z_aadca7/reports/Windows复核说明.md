# Windows 手动交接与离线复核

完整 ZIP 保存 06I 所有工作文件及冻结来源副本，包括 19 份依赖原字节、检索成员明细、修复前的负结果、技术报告和图表。CHAT_REVIEW 包保存准入结论、数值源、图表及关键可核验的来源，小包省略的原始文件可按完整清单回查。

将每个 ZIP 分别解压到单独的空目录。在对应目录执行下列只读核查（Windows 的 Python 3）。两条命令均不导入 MuJoCo：

```powershell
py -3 -B audit/portable_verify.py --root .
py -3 -B audit/readback.py --root .
```

第一条按各包自己的 `PACKAGE_SHA256SUMS` 核对成员、长度可读性和哈希；第二条复核 76 个签名内文件摘要、冻结状态与候选身份、搜索结果、生产信任及准入范围。历史候选签名的密码学校验记录位于 `audit/input_identity.json`，用途为候选来源核验。两个包中的 `SHA256SUMS` 均为完整版本索引。包外 `HANDOFF_SHA256SUMS`、逐文件清单及双包独立解压回执可用于核对下载/复制结果。若需从手动交接目录发给另一个窗口，可直接选取文件名以 `_WINDOWS_HANDOFF.zip` 或 `_CHAT_REVIEW.zip` 结尾的文件。

八图数值源保存于 `figures/numerical_sources`。如需重绘，在单独输出目录运行 `py -3 -B figures/plot.py --output <独立输出目录>`，依赖 NumPy 和 Matplotlib；图表清单记录交付版本 SHA-256。图 5 的灰点是冻结参考，两个最终候选均无本轮 FCL 实测点。全文档与图表均为技术审计资料。

当前结论为 BLOCKED。补证所需历史二进制的期望路径和 SHA-256 见 `mjb_recovery/final_receipt.json`。手动交换 ZIP 不产生实验许可。
