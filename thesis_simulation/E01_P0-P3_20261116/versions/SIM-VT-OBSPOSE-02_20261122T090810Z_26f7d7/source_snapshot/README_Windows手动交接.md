# SIM-VT-OBSPOSE-02 Windows 手动交接

将所需 ZIP 和同名 `.sha256` 文件复制到 Windows。完整包用于复核研究资料，小包用于审阅主要证据。两包均保留原始逐步沉降记录、末态、原守卫结果、最终决策和独立校验脚本。

1. 在 PowerShell 中执行 `Get-FileHash -Algorithm SHA256 .\包名.zip`，和同名 `.sha256` 的值核对。
2. 在较短的新路径分别解压两个包，例如 `C:\vt\full` 和 `C:\vt\chat`。进入各自包含 `文件清单.csv` 的根目录。
3. 执行 `py -3 -X utf8 -B .\source_snapshot\verify_release.py .`。脚本仅使用 Python 3 标准库，打印实际验证的成员数、准备沉降步数、稳定窗口、几何文件摘要、正式试次与曝光数。完整包和小包的科研读回字段应完全相同。
4. 打开 `results/decision.json` 和 `reports/` 中的中文报告。看每个方案时同时核对 `results/schemes.csv` 与 `results/window_summary.json`。

`文件清单.csv` 登记包内每个资料文件的字节数及 SHA-256，其中包括该包自己的 `SHA256SUMS`。两个包的成员范围有别，因此整个包的 SHA 和文件数各自计算。Ubuntu 版本根的外部 `SHA256SUMS` 另覆盖两个已生成的 ZIP、外部清单及独立解压回执。

`audit/handoff_parent_links.csv` 登记上游只读链接、链接文本 SHA、实际文件的字节 SHA，目录级链接登记可用的父归档清单及其 SHA。目录条目的 subtree_ledger_sha256 对父清单下匹配路径及哈希的排序记录计摘要，不是整目录实时逐个文件验证。完整上游资源留在原归档，解压后的复算仅使用包内文件。准备沉降与正式观察分别计数，查阅和校验均不会启动机器人、相机、检测或仿真。

两包保留本轮真实轨迹 `raw/independent_settled/trajectory.jsonl`，并单列经原哈希核对的父轨迹 `audit/OBSPOSE01_reference_trajectory.jsonl`。程序逐步比较两者的七个动力学字段，再用实际稳定窗口和投影面积重算各构型覆盖率，核对所选的原生规划及连续间隙。请在空目录解压，校验也会核对是否意外多出文件。
