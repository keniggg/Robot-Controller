# Windows 手动交接｜SIM-VT-STATE-BRIDGE-02

把 ZIP 原样交给 Windows Codex。可以先解压到短目录（例如 C:\vt-bridge）。先读 manifest.json、evaluation/acceptance.json 和 reports/。压缩包逐文件 SHA-256 位于包内及 ZIP 同目录的 文件清单.csv；ZIP 自身哈希和验证回执也在同目录。

本轮实际验证两套 MoveIt 静态 RobotState：原模型严格 mimic 不能表达非对称，而只读模型原样读回八个关节。同时核对了实际 MuJoCo FK 与碰撞几何。实测相机版 Grasp_base 与原 native 碰撞网格不同，场景契约未签发，FCL、规划和新物理步均未运行。不能把日志中原始候选位置或只读模型作为运动授权。

- evidence/ 为可携的历史封存输入与代码。models/frozen_scene/ 为可查的冻结资源；models/research/ 仅为静态研究 URDF。
- runs/ 中 native_stdout.json 为实际只读原生读回结果，JSON 本体与原始标准输出记录分别有哈希。Ubuntu ROS/MoveIt ELF 和依赖不作为 Windows 启动包。
- 可用 `py -3 -B source/make_windows_handoff.py --verify "ZIP完整路径"` 复核 ZIP 文件和成员数据。追加 `--external-list "文件清单.csv的完整路径"` 也可逐字节对比外部清单。
- 后续本毕业设计的每次新版本都在其 handoff/ 目录生成同样的 Windows 手动 ZIP、逐文件清单和校验回执。应先验收实验数据，再按明确白名单打包；不要求复制 Linux 运行库，不让打包触发硬件、仿真或规划。
