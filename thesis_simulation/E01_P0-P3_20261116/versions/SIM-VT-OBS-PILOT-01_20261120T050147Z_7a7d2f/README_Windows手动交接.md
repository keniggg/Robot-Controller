# Windows 手动交接｜SIM-VT-OBS-PILOT-01

解压到短路径，先读 `manifest.json`、`results/acceptance.json` 和总报告。ZIP 内外的 `文件清单.csv` 为 UTF-8 BOM，旁车提供 ZIP 哈希及独立解压核验回执。

起点预检裸帧在 `raw/preview/vision/`。物理先导在视觉初始化中止，`raw/physical/vision/` 没有运行曝光。RGB 是无叠加原始 PNG，深度是米单位的 NumPy 数组。展示截图另存。单调墙钟用于实际运行耗时，仿真帧龄描述采样和取用之间的仿真钟差。任何是否可融合的结论须分别看模型检测、跟踪、质量和计时记录。

本先导保持双指命令，不含抓取。监督文件仅供事后评价。Q1、V1/V2、YOLO 保持冻结，M0–M6 保持 HOLD。Windows 包用于只读审计，历史绝对路径仅用于来源追溯。无需启动 ROS、设备、仿真或推理即可复算已归档轨迹和时间链。
