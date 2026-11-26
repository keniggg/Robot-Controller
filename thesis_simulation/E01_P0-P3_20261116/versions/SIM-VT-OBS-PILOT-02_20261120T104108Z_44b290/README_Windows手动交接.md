# Windows 手动交接｜SIM-VT-OBS-PILOT-02

从 ZIP 解压到短路径，先读 `manifest.json`、`results/acceptance.json` 和总报告。旁车文件清单采用 UTF-8 BOM。ZIP 的 SHA-256 与独立解压复算回执一并提供。

`raw/physical/` 是首个零步进、零写入的初始化失败。正式物理和在线视觉原件位于 `raw/physical_attempt_002/`。预热和同进程预检各自有独立帧身份，正式 RGB-D 位于该次试验的 `vision/`。原始 RGB 为 PNG，原数值深度为米单位 float32 NPY。论文截图在单独目录，带有身份标签。视频的 15 Hz 是仿真时间回放速度。

同目录 `复现说明.md` 给出仅依赖 Python 标准库的轨迹、因果时序、逐文件 SHA-256 复算。离线视觉推理的正式回执在 `results/offline_reconciliation.json`，原执行入口、日志与冻结依赖记录可用于 Ubuntu 源证复核。此包用于手动交接。
