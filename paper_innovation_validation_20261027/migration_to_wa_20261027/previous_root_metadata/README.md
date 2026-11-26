# 论文创新点研究验证：独立保存

**本窗口只负责论文创新点的研究可行性与验证。正式机械臂抓取不得使用这里保存的实验方法；正式任务继续使用原有补充视角抓取流程。**

- [任务范围](TASK_SCOPE.md)
- [正式抓取禁用说明](PRODUCTION_EXCLUSION.md)
- [原路径到现路径映射](relocation.json)
- [迁移核验回执](migration/RECEIPT.json)
- [迁移命令与日志](migration/commands_and_log.jsonl)
- [源文件原始身份与 SHA 清单](migration/inventory_before.json)
- `sources/`：已迁出的准备版与被动接线候选源码；两版封口保持。
- `run_records/`：两版对应的离线运行资料、日志、源码包、SHA、报告和模拟故障。

所有迁入文件按原字节保留；旧 README 和命令是历史记录，其原路径通过 relocation.json 查询。旧的生产接线/采集指令已被禁用说明覆盖，不得照搬执行。在用项目中不保留这些目录或指向它们的符号链接。只在在用项目 AGENTS.md 添加本窗口隔离要求，没有修改生产源码、配置或逻辑。

本轮只迁移和说明，没有操作设备或进行补充视角抓取。
