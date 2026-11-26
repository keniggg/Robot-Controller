# 论文创新点研究验证：独立目录

当前位置：`/home/zhuyupei/alicia_wa_full/paper_innovation_validation_20261027`。

**正式抓取流程不得使用本目录的研究代码、候选接线和处理方法，正式任务继续原有补充视角抓取流程。** 允许执行文件迁移，以及用户明确指定的只读阅读文件命令。

本窗口生成的准备版、接线候选、测试、运行资料、源码包和全部迁移代码均已整体归入此目录。后续本窗口的研究代码也在这里独立保存，不混入正式 src 或启动配置。

- [任务范围](TASK_SCOPE.md) / [正式抓取禁用说明](PRODUCTION_EXCLUSION.md)
- [路径映射](relocation.json)
- [本次路径更正与核验回执](migration_to_wa_20261027/RECEIPT.json)
- [本次迁移命令与日志](migration_to_wa_20261027/commands_and_log.json)
- `sources/`：两版代码、冻结来源及候选；原字节和内部 SHA 未改。
- `run_records/`：两版完整运行交付与模拟证据；原结果和内部封口未改。
- `migration/`：上次迁移的代码、日志和回执，按历史原样保留。
- `migration_to_wa_20261027/previous_root_metadata/`：路径更正前的外层 README、说明、映射和 SHA/封口原件。

旧绝对路径通过 relocation.json 查询。历史部署或采集命令不构成当前生产接入/设备操作许可。CATKIN_IGNORE 与 COLCON_IGNORE 将本研究目录排除在 ROS 包发现之外。本轮仅迁移并更新文档，没有操作设备或执行抓取。
