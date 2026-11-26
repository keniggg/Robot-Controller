# Windows 手动交接

完整包保留本轮新 MJB、构建入口、原始计数、数值输入、资格化脚本、证书、技术报告和技术图。CHAT_REVIEW 用于快速审阅，包含构建及验收摘要、失败记录，以及完整包独立解压后的复核回执。解压时选择较短的新目录，保留包内相对路径。

每个包内的 `PACKAGE_SHA256SUMS` 按相对路径列出实际成员。完整包内另有版本来源清单 `SHA256SUMS`。整个 ZIP 的摘要与两个包独立解压的结果保存在原交付目录 `handoff/ZIP_SHA256SUMS` 和 `handoff/INDEPENDENT_EXTRACTION_RECEIPT.json`。这些文件须随需要单独提取。完整包的实际解压经过 Windows 小包携带的公开回执复核。Windows 本机可以在 PowerShell 中按相对文件名调用 `Get-FileHash -Algorithm SHA256`，核对包内清单和外部摘要。

原生复核需要 Ubuntu x86-64 以及 `validators/static_probe_identity.json` 列出的冻结 MuJoCo/FCL/宿主依赖路径和摘要。使用原生复核入口时，先将完整包解压至空目录，再在包根运行以下命令，指定此前不存在的输出目录。

```sh
python3 -B validators/recheck.py --sha256 d552981ff54d2c32d0db776b0d26658778e6f424652b55d996681e5da097f645 --out /absolute/new/output
```

`handoff/verify_extracted.py` 对这次独立 MJB 读回、数学证书树、参考序列和分支时钟进一步对账。两个入口均无 XML 编译调用。原生验收工件的可执行位记录在 ZIP 元数据中；本轮 SSD 复验按此元数据恢复。原生依赖在其他机器上缺失时，可先完成文件散列与原始结果核对。新动态试验需另行决定。
