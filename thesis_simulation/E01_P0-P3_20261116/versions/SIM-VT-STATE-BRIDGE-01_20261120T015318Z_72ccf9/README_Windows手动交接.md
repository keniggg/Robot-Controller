# Windows 手动交接｜SIM-VT-STATE-BRIDGE-01

将本 ZIP 原样交给 Windows Codex 即可。可以先解压到短路径（例如 `C:\vt-bridge`）；包内第一站是本说明、`manifest.json` 和 `reports/`。续接前读取最终验收表和原生回执，区分原始归档、恢复后独立读回与软件构造测试。

- `文件清单.csv` 以 UTF-8 BOM 编码，逐条保存包内证据的相对路径、字节数和 SHA-256。Linux 冻结来源的绝对路径只用来追溯，Windows 不应按这些绝对路径调用原平台。
- ZIP 文件旁另有相同的 `文件清单.csv`、ZIP 自身的 `.sha256` 和 `ZIP校验.json`。外部 ZIP SHA-256 可用 PowerShell `Get-FileHash -Algorithm SHA256 -LiteralPath '完整ZIP路径'` 核对。
- ZIP 内部的每个文件可用 `py -3 source/make_windows_handoff.py --verify '完整ZIP路径'` 读回验证；如同时提供外部清单，可追加 `--external-list '清单路径'`。
- 这是本轮证据和可移植软件检查的交接。运行源码仅在审计明示平台上才适用；不要从包中执行真机指令、启动生产节点、改变夹爪限位、重做沉降或自动开展大规模试验。真实状态的两指原始位置必须保持不截断、不强制镜像，也不能用 CAD 净隙反推状态。
- 应依据回执确定是否曾实际进入 FCL 评估。原生预检拒绝不等于碰撞结果；未通过同状态起点与碰撞准入时，不以此包发出执行或规划指令。

## Windows 接续顺序

1. 读 `manifest.json` 和七份报告。`runs/restore_v3/restore_identity.json` 是本轮成功的零积分读回；`evidence/parent/native_rejection.json` 是 SETTLE-03 的真实原生**输入拒绝**。`evaluation/native_admission.json` 是本轮起点边界，实际 FCL 为 BLOCKED。
2. 需要源码时查 `audit/windows_source_crosswalk.json` 的 `bundle_path`。带原 Linux 路径的冻结索引用于追溯；包里不含 Ubuntu 的 ROS/MoveIt 二进制和设备连接运行环境。
3. 可从解压根用 `py -3 -B -m unittest discover -s tests -p test_gripper_state_mapping.py -v` 复核 10 个软件用例；可用 `py -3 -B source/verify_restore_mapping.py runs/restore_v3/restore_identity.json` 核对实际读回。这两项都不运行积分和规划。
4. 如需重建论文图，先在可用的 Python/Matplotlib 环境运行 `source/plot_archived_gripper_state.py`，以包内 `evidence/parent/trajectory.jsonl` 和 `evidence/parent/settling_result.json` 作为已校验输入。图表示的是已封存的旧轨迹。
