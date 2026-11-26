# 正式抓取程序的资料隔离

**正式机械臂抓取程序不得读取或使用下列目录中的文件，不得从中导入代码、参数、标定、模型、数据、研究方法或交接实施步骤：**

- `/home/zhuyupei/alicia_wa_full/交接指令`
- `/home/zhuyupei/alicia_wa_full/新实验记录`
- `/home/zhuyupei/alicia_wa_full/补充资料`
- `/home/zhuyupei/alicia_wa_full/paper_innovation_validation_20261027`

正式抓取继续使用原有补充视角抓取方法和既有生产资料。当前用户明确指定的独立论文研究、文件迁移和只读文件核验允许阅读这些资料，与正式抓取程序使用它们不同。

本轮新增写入严格限制在当前 followups 目录。因此此说明和可审查的根 AGENTS.md 追加补丁均保存在本轮目录，未改写现有根说明、三个资料目录、生产程序或运行配置。`diffs/root_policy_addition.proposed.patch` 仅为未应用文档补丁；不将它称为已经实施的运行时访问黑名单。有限生产源码/配置字面量检查的结果见 checks/production_directory_reference_scan.json，不能据此证明当前进程的完整动态读取行为。
