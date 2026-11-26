# Windows 手动交接｜SIM-VT-CONTROL-HANDOFF-01

把本 ZIP 原样交给 Windows Codex。解压到短目录后，先读 manifest.json、results/acceptance.json 和 reports/ 总报告。文件清单.csv 同时位于包内及 ZIP 同目录，以 UTF-8 BOM 编码，包含每个交付文件字节数和 SHA-256。同目录还保存 ZIP 的 SHA-256 与独立解包核验回执。

- raw/ 的源时钟和原始步号是仿真来源证据。保持续跑沿用源组，不是新的 T1–T6 独立源组。科学图及截图均标注 simulation-derived；截图的外部展示相机与腕部观测相机分开。
- 保持参考相同不表示机械臂位置绝对不动。实际指位和独立参考都保存；不要把实际指位截断、平均或镜像后用作命令。恢复写入和运行中原 writer 调用分别记账。
- FCL 是离散快照检查，MuJoCo 是独立的逐步运行核验；二者不是等价的连续碰撞证明。包内的契约仅为已经归档的一次性检查证据，不应用来执行新命令。
- 本交接不包含主机运行库或原生 ELF。不要从 Windows 包自动启动硬件、训练、规划或重跑物理实验。只读复算见 复现说明.md，并可用 `py -3 -B source/make_windows_handoff.py --verify "ZIP完整路径"` 验证 ZIP 成员；如有旁车清单，追加 `--external-list "文件清单.csv完整路径"`。
- 后续新研究版本仍沿用 handoff/ 之下的 ZIP、逐文件清单、ZIP 哈希与验证回执。
