# Windows 手动交接｜SIM-VT-COLLISION-ALIGN-01

将 ZIP 原样交给 Windows Codex。解压到短目录后，先读 manifest.json、results/acceptance.json 和 reports/ 的六份报告。包内与同目录均有 UTF-8 文件清单.csv，逐文件包含字节数和 SHA-256；同目录另有 ZIP 哈希及 ZIP校验.json。

- 本轮真正调用一次原生 MoveIt/FCL 静态碰撞检查。八关节和实际 carton 位姿均保留；原生实测相机三角网无碰撞，MuJoCo 编译凸包只导出，未运行 FCL 凸包诊断。世界—世界未查询。
- configs/ 中一次性契约是已经消费的历史证据，不可重新执行。无运动许可。Windows 包不包含 Linux 原生二进制或运行依赖，不要自动执行 MuJoCo、重跑 FCL、启用 ROS/硬件或启动正式任务。
- 可用 python -B source/make_windows_handoff.py --verify "ZIP完整路径" 核对内容；如同时有外部 文件清单.csv，可追加 --external-list 参数独立比对。只读复核命令见 复现说明.md。
- 后续本毕业设计每个新 SSD 版本仍生成 handoff/ 的 Windows 手动交接 ZIP、逐文件清单、ZIP 哈希和校验回执。保留原始报告、源码、CSV、日志及科研图；重复 raw 流、二进制和主机缓存按白名单保留在 SSD，不增大交接包。
