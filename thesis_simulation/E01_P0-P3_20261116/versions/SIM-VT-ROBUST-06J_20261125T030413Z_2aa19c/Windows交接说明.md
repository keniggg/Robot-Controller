# Windows 手动交接

完整包包含十项原始 STL、台架源文件、外部检索回执、42 项证书来源文件的可核对副本、技术报告、图表和复核代码。CHAT_REVIEW 小包保留数值源和逐件哈希，省略十项 STL 原始字节。两个包各自包含对应成员的 `PACKAGE_SHA256SUMS`，以及整版的 `SHA256SUMS`。

分别解压到两个空目录，进入各自的解压根进行只读复核：

```powershell
py -3 -B audit/portable_verify.py --root .
py -3 -B audit/readback.py --root .
```

先读 [technical_report.md](technical_report.md) 和 [next_stage_readiness.md](next_stage_readiness.md)。归档的旧构建代码只供核验来源。若 Windows 已有更新的外部检索结果，优先交回原回执和其来源；只有明确登记且尚未覆盖的项目子目录需要补查。补查说明见 [Windows 定点补查](external_search/Windows定点补查说明.md)。

复核技术图可使用 `py -3 -B figures/render.py --out <独立输出目录>`，需 NumPy、Matplotlib 和支持中文的字体。随包的 PNG/PDF 可直接查看。正式编译和运动授权均为零。
