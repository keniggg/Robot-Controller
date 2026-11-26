# 真机与仿真源码快照（2026-11-25）

此分支保存上传时的本地源码，包括尚未提交的修改。根目录 `src/`、`tools/`、`srv/`、`docs/`、`deployment/` 和 `.runtime/` 中的源码来自实际部署工作树 `/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade`，基准提交为 `6c6c9146b78648c36d3ca6935cbb214023e85b56`。

| 目录 | 内容 |
| --- | --- |
| `src/` | 真机驱动、SDK、电子皮肤、上位机、感知、规划与控制源码，ROS 接口、配置、机器人描述及 CAD；同时保留原有 arm-mujoco 工程 |
| `tools/`、`.runtime/` | 真机配套工具、启动入口、诊断及验证脚本 |
| `simulation_validation/` | 独立 MuJoCo 仿真、历史回放、虚拟传感器、GPU 接口和验证代码 |
| `thesis_simulation/E01_P0-P3_20261116/` | SSD 论文仿真工程的 `project/`、脚本、复现说明及 `versions/` 内的源码、配置和模型描述；含最新 SIM-VT-ROBUST-06K-REQUAL-01 代码 |
| `workspace_reference/` | 项目根工作树中的源码副本，保留其独立内容；真机部署来源见本说明首段 |
| `paper_innovation_validation_20261027/` | 原有隔离研究准备代码，继续受其 `PRODUCTION_EXCLUSION.md` 约束 |
| `snapshot_metadata/` | 来源目录、文件 SHA-256、Git blob、文件模式与保存范围 |

保留相对目录与原始源码字节，不修改原工作树、设备、ROS、仿真状态或部署。研究和仿真目录仍与真机流程隔离；此源码备份不代表通过实机、完整任务或实时性能验收。

## 保存范围

保存项目源代码、测试代码、静态配置、ROS 消息/服务、URDF/MJCF 和 CAD 网格。运行依赖中的第三方安装目录（vendor、虚拟环境、site-packages）、构建和 devel 产物、编译二进制、MJB、模型权重、图像采集、原始实验录制、大型运行结果及凭据不在本次源码上传范围内。版本目录中单独编写的构建脚本和编译器源码也保留。历史实验记录的本地保存策略继续生效。

历史说明、清单或源码可能包含原机器的绝对路径以及被排除的本地依赖引用。它们按原字节保存；本分支并非包含全部依赖和原始实验数据的独立运行包，已有历史 SHA256SUMS 也不是本次源码上传的完整文件清单。以 `snapshot_metadata/SOURCE_FILES.csv` 和 `snapshot_metadata/SHA256SUMS` 为本次保存的源码核验依据。

本次只做文件完整性与上传读回核验，不运行机器人、物理步进或功能回归。

为便于在其他机器和 GitHub 直接读取，原源码中的符号链接已在此上传副本内转换为其目标文件的实际源码字节。本机原链接和目标文件均未修改。`SOURCE_FILES.csv` 的 `source_link_target` 与 `source_link_sha256` 保留原链接目标和链接字符串的哈希；`sha256`、`git_blob` 与 `mode` 对应此分支上传后的实际文件。可在仓库根目录运行 `sha256sum -c snapshot_metadata/SHA256SUMS` 核对全部源码和配套文件。
