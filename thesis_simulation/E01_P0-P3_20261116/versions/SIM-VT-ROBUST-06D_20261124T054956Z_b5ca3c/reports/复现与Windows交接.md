# Windows 手动交接与复核

完整包位于本版本 handoff，内有 06D 研究源码和数据、完整论文与图表、所引用的 06C 完整交接 ZIP、停稳判据源文件及按路径保存的历史视觉主输入。CHAT_REVIEW 用于审阅结论、统计表和图，较大的证明数组及父版本原件在完整包中。使用包旁对应 .sha256 校验 ZIP 字节。[本地输入清单](../audit/portable_inputs.csv) · [判定](../admission/decision.json)

1. 分别解压至两个空目录。在各自解压根执行 `python -B audit/verify_package.py --root .`，程序检查成员集合及 PACKAGE_SHA256SUMS 中每个文件。Windows PowerShell 可用 `Get-FileHash -Algorithm SHA256 <ZIP文件>` 校验包本身。压缩包旁的双包回执保存本次在 SSD 上独立解压的数目及摘要。
2. 在完整包有 NumPy 的 Python 环境中执行 `python -B supervisor_integration/final_review.py`。只读检查预期为有限诊断 986、完整通过 0。完整包也可直接运行 `python -B phase2_preparation/check_dataset.py --self-test` 核验分组与因果字段。
3. 重建原生离散研究需与本次一致的 Ubuntu、MuJoCo 3.2.3 原生二进制及被冻结的版本树。父版本的路径、文件、程序摘要在 audit/primary_sources.csv、audit/baseline.json 以及 06C 交接 ZIP 中。若需重算，在新的研究副本保留相对目录拓扑，将父版本作为只读输入。隔离运行入口为 nonlinear_invariance/launch.py，数学扩展使用静态原生查询与独立离散方程；不得改为 mj_step。归档生成程序普遍拒绝覆盖已有输出。
4. 读回研究结论先看 reports 下的总报告，再看 admission/准入矩阵.csv、terminal_sets/terminal_set_certificate.json 和 prefix_coverage/timing_subcases.csv。研究报告采用八个广义坐标、八个速度、八个 warmstart；参考冻结后使用 2 ms 模型时间。本机进程耗时单列在 wallclock_monitor。
5. 图表共用 thesis_figures/extract.py 和 plot.py。figure_manifest.json 在 thesis_figures 内，列有每图的数值源、脚本、PNG 和 PDF 摘要。论文及阶段二协议的链接复核由 thesis_draft/verify_paper.py 执行，完整档案环境需要可访问已登记的父版本原件。

Windows 交接范围为文件读回与研究审查。首次积分预算见 admission/首次积分预算.json。
