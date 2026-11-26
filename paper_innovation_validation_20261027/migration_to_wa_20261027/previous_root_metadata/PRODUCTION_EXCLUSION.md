# 正式抓取禁用本实验方法

**正式机械臂抓取任务不得使用本目录保存的实验方法。继续沿用原有补充视角抓取方法和现有生产流程。**

禁用范围包含 rgbd_recorder_prep_20261027T030256Z、rgbd_passive_wiring_20261027T062204Z、candidate_ws 内的候选 camera_node / passive_owner / passive_bootstrap，以及相关 recorder、请求票据和历史采集/部署命令。这些文件仅保留作论文创新点的独立研究验证与问题回溯，不构成生产部署许可。

sources/ 和 run_records/ 中的旧 README、context.json、命令、绝对路径与封口按原字节保留，因此其中曾出现的“生产候选”“未来采集命令”是历史材料，不能照着用于正式抓取。relocation.json 提供原路径到当前路径的映射；此禁用说明与 TASK_SCOPE.md 是当前约束。

实际抓取源码、启动配置、控制逻辑和运行锁未由迁移修改。唯一在用项目内的持久改动是 AGENTS.md 的本窗口任务隔离说明，供以后交接避免误用；不影响程序执行。
