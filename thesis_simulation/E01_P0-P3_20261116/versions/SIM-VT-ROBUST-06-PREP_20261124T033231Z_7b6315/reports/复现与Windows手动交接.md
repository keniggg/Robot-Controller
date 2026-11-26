# 复现与手动交接

完整 ZIP 包含研究副本、台架 MJCF 和网格、FCL 代码、软件故障注入、原始回执与六组图。CHAT_REVIEW 适合核阅结论与轻量证据。每个包解压到不同空目录，使用 `python source/verify_package.py --root .` 核对本包的 `PACKAGE_SHA256SUMS`。完整包的 `SHA256SUMS` 登记版本全部研究文件。小包中的同名清单供定位完整包的文件使用。Linux 原生二进制和依赖绑定版本见 `audit/fcl_binary.json`。Windows 可直接阅读报告、CSV 和图表。

在相同 Ubuntu 环境使用单独的可写复现副本，保留封存目录。原版本绝对路径位于来源清单，外部资产须能按 SHA 定位。原生路径和实测几何读回使用 `/usr/bin/python3`、原 MuJoCo 3.2.3 和 FCL 0.6.1。研究脚本不启动 ROS 节点。复现依次使用以下入口。

|步骤|入口与预期输出|
|---|---|
|父文件对账|运行 `python3 -B source/verify_inputs.py audit/new_parent_check.csv`，逐文件与父版本清单比较。|
|独立模型与静态 FCL|台架模型在 `models/stop_bench/`；建模、全机械范围、局部界的复核入口在 `geometry/build_bench.py`、`geometry/verify_range.py`、`geometry/local_range.py`。详见 P2 报告。重建正式封存文件应在一次性副本执行。|
|软件故障注入|运行 `python3 -B tests/owner_tests.py --output <新的输出目录>`；回读 `tests/owner_cases.csv` 和 `owner_audit/events.jsonl`。|
|测量接口|运行 `python3 -B tests/measurement_cases.py`；完整配对与历史姿态复核见测量报告。|
|原生零步接线|核对 `source/build_clearance_helper.py --inspect-existing`；Linux 本地编译新副本时使用同一源文件与 FCL 环境。运行 `python3 -B source/launch_private_probe.py bench_wiring_probe`，在新建隔离输出中生成 `pipeline.json`、`pairs.json` 及 `measured/`。私有 namespace 和 seccomp 必须可用；启动失败时保留日志。|
|首次积分清单|运行 `python3 -B source/admission_readback.py` 仅读已有结果。该入口不提供运动参数。|
|图表|在复制出的可写版本中执行 `python3 -B figures/plot_figures.py`；以 `figures/figure_manifest.json` 定位每张图所用的数据和脚本。PDF 元数据可随重建时刻变化，核对数值源与归档文件分别进行。|

构建早期的隔离进程曾因原生 FCL 的动态库路径未传入而返回 127，见 `isolation/probe_key5megh/child.log`。后续只为静态检查子进程指定原库所在目录，经独立隔离重跑并核验 85 对。完整包保留修正前后的回执。绘图早期因脚本相对路径处理在首图登记时退出；已修正为解析脚本绝对路径并重建六组文件。
