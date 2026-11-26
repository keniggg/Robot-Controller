# 真实 owner 量测桥：独立研究代码交付

已实现可接收真实数据的 `src/research_host.py::bind_live`、实际 owner 方法桥、六平面同读记录、有界异步 writer、纳入截止／在途收尾／排空 watchdog，以及独立采后验收。真实分支要求外部一次授权和同进程已有的独立研究 owner，代码并非永久 ready=false，也不靠删除旧禁用语句接通。

本轮只做代码和离线验证。没有真实 owner 实例、设备连接、ROS 订阅或真实记录；`config/live.defaults.json` 的 enabled=false。60 次／8 秒／0+60 和 30+150 均 pending，未生成 confirmed/approved_once 真实票据。

当前目录：`/home/zhuyupei/alicia_wa_full/paper_innovation_validation_20261027/followups/real_owner_measurement_bridge_20261028T044505Z`。目录名使用实际 UTC 2026-10-28，工作站 America/Los_Angeles 仍为 2026-10-27。所有新增写入在本目录，未来另行授权的独立 RGB-D 运行输出按既有约定放 picture/rgbd_upstream_sessions 的新会话。

- 真实入口与接入契约：[REAL_BRANCH.md](REAL_BRANCH.md)、[src/README.md](src/README.md)。
- 调用点、原始来源及六平面：[CALLPOINT_MAP.md](CALLPOINT_MAP.md)、[sources/final_path_mapping.json](sources/final_path_mapping.json)。
- 截止、收尾、失败优先及计数：[LIFECYCLE_AND_COUNTS.md](LIFECYCLE_AND_COUNTS.md)。
- 分阶段阻断与仍待确认内容：[REMAINING.md](REMAINING.md)。
- 运行结果和命令：[runs/README.md](runs/README.md)、[OFFLINE_RESULTS.md](OFFLINE_RESULTS.md)、[logs/COMMANDS.md](logs/COMMANDS.md)。
- 全部新增文件绝对地址见 `ALL_NEW_FILES.txt`；源码差异见 `diffs/SOURCE.diff` 和 `diffs/FINAL_REVIEW.diff`；SHA 见 `SOURCE_SHA256SUMS`、`SHA256SUMS` 及各自 .sha256，封口见 `SEALED.json`。

最终实现的 62 个新用例、5 个 CLI 探针通过，应用测试耗时 22.540049 秒。原日志核验经 7 个解析器用例修正后通过；保留所有原失败汇总，不覆盖。旧封存 200 项未重跑。旧研究 3456 文件及有限审查的 35 个生产参考文件核验未改，详见 checks/preservation_after.json；这不是对所有在用进程动态加载图的证明。

正式抓取不得使用本研究方法或依赖论文研究、交接指令、新实验记录、补充资料目录；继续原方法和原补充视角流程。此约定是范围限制，不是已部署的文件访问拦截器。没有改生产源码、参数、门限、运行锁或控制逻辑。模型／Stage2／抓取评价新增调用均为 0。

历史迁移前软件通过、迁移后离线通过、本轮桥接离线通过各自保留来源；真实设备、几何、创新效果与实物抓取均未验证。本次封口后停止，不运行真实入口。
