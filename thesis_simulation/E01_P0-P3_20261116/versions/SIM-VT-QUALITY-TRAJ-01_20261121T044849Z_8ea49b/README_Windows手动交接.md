# SIM-VT-QUALITY-TRAJ-01 Windows 手动交接

把 ZIP 解压到较短的目录，例如 `C:\vtq01`。包内 `文件清单.csv` 列出了每个文件的字节数和 SHA-256。验收状态见 `results/acceptance.json`。运行日志使用实际仿真源步和进程单调墙钟。回放分支的检测间断是本轮预先登记的故障假设。

## 只读读回

在解压目录中运行标准库复算器，将 JSON 输出与 `results/quality_trajectory_archive_readback.json` 比较。该工具复算模型和规划引用、实际积分和曝光计数、候选掩码 IoU、Q0/Q-age/Q1 的分母、误接受与拒识，并核对原始截图及图表的哈希。

```powershell
py -3 -I -B source\audit_quality_trajectory_archive.py --root .
py -3 -I -B source\audit_reference_execution.py --root .
```

第二条命令单独复核新参考的逐步执行、哈希和原限位证据，对应 `audit/runtime_reference_readback.json`。TRACK-01 和 QUALITY-02 的原跟踪、质量门及其配置可在 `source_snapshot/frozen_quality/` 查阅。

在 Linux 封存版本的根目录可用 `sha256sum -c --quiet SHA256SUMS` 核对版本文件。封存过程已在临时目录独立解压 ZIP，按逐件清单校验，并调用相同的只读复算器。回执 `独立解压核验.json` 与 ZIP 同目录。

## 数据和图表

`runs/` 保存实际 worker 日志和原始观测。`replays/` 保存因果输入、每种方法的门控前候选及输出。`supervision/` 保存预测封存后生成的监督。`results/quality_assessment/` 为按曝光、策略、事件和区间的统计。图表 PNG、PDF、数值源及原始与叠加截图均由 `figures/figure_manifest.json` 绑定。可以在安装 NumPy、Matplotlib 和 Pillow 的 Python 环境中，按清单中的命令将图表重建到新的目录。

ZIP 携带研究改动、配置、模型和结果。旧工作树的相对依赖及 Linux 构建路径保留在来源回执中，需要进行新的物理运行时，应使用既有 Linux 环境和本轮隔离记录来核查依赖。移交材料用于监督复核与论文数据追溯，正式 M0–M6 仍为 HOLD。
