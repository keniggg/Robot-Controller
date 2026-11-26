# Windows 手动交接与复现

Windows_手动交接 包含本轮研究版本的代码、数据、原生查询输入与回执、报告、图表及逐文件清单。CHAT_REVIEW 汇集报告、主要表格与论文图，供会话快速审阅。完整的上游物理轨迹、机器人资产与软件环境按封存版本、原路径及 SHA-256 引用。ROS/MoveIt/FCL 的原生查询在原隔离 Ubuntu 环境运行。

## Windows 只读验包

在干净的短路径目录分别解压两个包。使用 PowerShell 的 Get-FileHash 核对压缩包 SHA-256，再分别在各自解压根目录运行以下命令。校验工具只读取文件，无第三方依赖。

```
py -3 -B thesis_summary/verify_package.py --root .
```

PACKAGE_SHA256SUMS 是当前单个包内成员清单；根目录 SHA256SUMS 对应 SSD 完整版本。小包应以自身的 PACKAGE_SHA256SUMS 核验。handoff/双包独立解压回执.json 和各自的文件清单保存在 SSD。完整重复分析请在工作副本进行，以保留封存字节。

## 计算来源与顺序

| 模块 | 上游输入及复算入口 |
|---|---|
| P0–P2 | raw_index/trajectory_index.csv、source_verification.csv 与逐流 JSON 登记物理来源和哈希。NPZ 由 raw_index/extract.py 提取，统计由 raw_index/history_analysis.py、history_reports.py 生成。关节位置为 rad，左右滑轴为 m。 |
| P3 | segment_protocols/frozen_segment_parameters.json 绑定父版本冻结的 37,617 行轨迹。path_clearance/ 下保留误差放置脚本、静态隔离器、原始 q8 查询与回执。方法和最终有效文件以 P3 专题报告为准。恢复时原中断目录单列，完整退出回执是统计实际查询的依据。 |
| P4–P5 | stop_response/audit_historical_stops.py、worktop_geometry.py、stop_reports.py 分别读取真实停闭事件、做夹指—台面静态 FK 复算、形成报告。随后运行 stop_response/stopped_scene_join.py，核验同一步八轴与物体位姿、接触语义并补全报告。源码身份见 controller_audit/source_evidence_with_config.csv。 |
| P6–P7 | 在本版本的独立副本中运行 python3 -B safety_supervisor/replay.py，再运行 python3 -B tests/verify_offline.py。归档读取需保持版本间相对位置。单元检查可运行 python3 -B -m unittest discover -s tests -v。所有监督输出仅记录。 |
| P8–P9 | segment_protocols/compose_protocol.py 生成方案。thesis_summary/assemble.py 复核旧论文材料，先由 path_clearance/plot_finger_readback.py 生成指–盒专项图，再由 figures/plot_results.py 生成其余论文图并校验 8 图清单。绘图使用 Matplotlib、NumPy、Noto Sans CJK 字体和 Agg 后端。 |
| 完整性 | experiment_manifest.json 记录验收和计数；figures/figure_manifest.json 记录原数值和绘图脚本哈希。已有两个 ZIP 的发布目录封存后无需重打包。 |

压力映射有多种时序放置，计算行数大于独立原始采样数。读图或撰写论文时须保留原文中的源组、阶段、误差口径、单位、离散/连续区分和缺项。不同平台的压缩编码、PDF 元数据或原生 FCL 版本可能影响字节重建；数值复算与上述归档逐字节验包分别核验。
