# Windows 手动交接与离线读回

将任一 ZIP 独立解压至短路径，例如 `D:\H06\`。小包和完整包各有自己的 `PACKAGE_SHA256SUMS`。完整包另带 06G 原始完整 ZIP 和用户上传的 Windows 06G 复核包。首读文件为 `reports/SIM-VT-ROBUST-06H_技术总报告.md`、`atomic_preflight/qualification_receipt.json` 和 `admission/decision.json`。

在解压根目录运行以下只读检查。第一条使用 Python 标准库，第二条需 Python 环境已安装 cryptography。两条命令只核对文件，不加载 MuJoCo、模型或机器人软件。

```powershell
python -B audit/portable_verify.py --root .
python -B audit/readback.py --root .
```

完整文件与 SHA-256 在包内 SHA256SUMS，单包实际内容以 PACKAGE_SHA256SUMS 为准。外部绝对路径记录的是 Ubuntu 构建时核验的库和模型来源。Windows 可用二进制、反汇编和签名回执复查发布身份。若需要独立确认签名者，使用独立渠道核对候选公钥指纹 `2f9edc7d660b270efa74136efb52cbd4b54c15313e6b90059f8013ab33b77a08`。技术资料中保留了 XML 构建历史，历史程序仅供审计。当前验收为 BLOCKED。

七组图的 PNG、PDF、原始统计及脚本由 `figures/manifest.json` 关联。图1、图6分别使用发送者时间戳和独立见证者收到事件的时间戳。图中所有进入、返回和时间线均来自标识为 SOFTWARE_SUBSTITUTE 的软件工作进程。
