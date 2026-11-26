# SIM-VT-OBSPOSE-01 Windows 手动交接与复核

先读 [总报告](reports/SIM-VT-OBSPOSE-01_总报告.md) 和 [停止决策](audit/stop_decision.json)。本轮停止在独立沉降初态的 A/B 几何复核，尚未调度正式观察。几何比例以完整投影凸包与画幅的交集面积除以完整投影面积计算。

## 独立读回

1. 将任一 ZIP 单独解压到空目录。两个包均含 UTF-8 的《文件清单.csv》，给出每个有效载荷的长度及 SHA-256。完整包保留原生查询、轨迹和现场回执。CHAT_REVIEW 含关键原始沉降轨迹、冻结协议、几何结果、表格、脚本及 PNG。
2. 在解压目录执行 `python -B source_snapshot/verify_release.py .`。只用 Python 3 标准库，读回 18 个历史对照、初态步序、连续稳定窗、A/B 投影面积及停止条件。可用 `python -B source_snapshot/make_windows_handoff.py --verify "交接包的实际路径.zip"` 逐成员验证压缩包。
3. [名义冻结构型](plans/geometric_selected_pair.json)、[连续轨迹间隙](plans/native_selected_linear_bound/continuous_result.json)、[逐步沉降](raw/independent_settled/trajectory.jsonl)、[状态恢复](audit/init/independent_camera_settled/readback.json) 与 [沉降后静态投影](results/geometric_settled_readback.json) 组成决策链。两个构型的实拍曝光分母均为零，历史图只作对照。
4. [图表清单](figures/figure_manifest.json) 给出每组的图、数值源、脚本和 SHA-256。[重建记录](audit/figure_rebuild.json) 给出六组结果。需要在可访问父版本与归档运行环境的独立副本中复算采用绝对路径的研究脚本。Windows 上的标准库读回无需该环境。
5. [原始来源](audit/source_lineage.csv)、[历史曝光索引](results/historical_controls.csv) 和 [只读别名](audit/readonly_parent_links.csv) 提供上游路径及文件 SHA-256。目录型别名仅登记引用目标。完整包保存本轮实际生成的研究载荷；上游原始 RGB-D、冻结权重和借用的父环境按引用定位。
6. `source_snapshot/obspose_*.pyinc` 及其构建入口保留了正式分支的准备文本。正式分支未调度。封存复核只需读数据，不需要启动仿真或检测程序。

包外《双包独立解压回执.json》记录 Ubuntu SSD 上两个空目录的逐字节复核及科研计数读回。两包各有独立的 SHA-256 文件。正式 M0–M6 保持 HOLD。
