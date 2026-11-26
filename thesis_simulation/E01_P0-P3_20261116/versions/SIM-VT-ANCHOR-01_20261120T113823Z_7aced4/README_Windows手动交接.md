# Windows 手动交接｜SIM-VT-ANCHOR-01

解压到较短的路径，打开 `manifest.json`、`results/acceptance.json` 和中文总报告。请保留 ZIP 同目录的 UTF-8 BOM 文件清单、ZIP SHA-256 和独立解压回执。

五张历史对照的原始 RGB-D 在 `evidence/p1_inputs/`，逐帧推理结果在 `raw/p1/`。P2 的候选诊断状态、冻结视觉预览、单独掩码评分分别在 `raw/p2_*`。按 `results/p2_summary.json` 判定哪些有实测预览，正式曝光以实际物理记录为准。PNG、PDF 与数值源见 `figures/`。纸盒可见掩码属于离线监督，来源和滞留的首候选阶段标记见审计目录。

仅依赖 Python 标准库的核对命令见 `复现说明.md`。只读检查无需连接硬件、重新渲染或重新运行模型。
