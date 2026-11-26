# 独立研究副本路径适配与迁移后离线交付

本轮仅在当前 followups 目录新增文件，原封存资料、三个研究资料目录、正式源码/配置/运行锁与现有根说明均未改。

| 验收阶段 | 结论 |
|---|---|
| 迁移前软件记录 | 准备版53、接线版102，保持历史身份及旧SHA |
| 本次迁移后离线 | 准备副本73、接线副本127，共200个版本/用例组合；3个入口探针通过 |
| 真实设备 | 尚未验证；真实配置关闭，无部署/采集 |

- [最终回执](FINAL_RECEIPT.json) / [运行README与失败修正历史](runs/README.md)
- [来源/输出路径映射](PATH_MAP.md) / [完整源码差异](diffs/source_changes.patch) / [旧新SHA矩阵](diffs/source_sha_matrix.json)
- [准备副本源码说明](src/prep/README.md) / [接线副本源码说明](src/passive/README.md)
- [实际读写审查](IO_AUDIT.md) / [TF与时效验收缺项](TF_AND_CONTEXT_GAPS.md) / [剩余阻断](REMAINING.md)
- [正式抓取资料隔离规则](PRODUCTION_EXCLUSION.md) / [下一阶段方案，未执行](NEXT_ISOLATED_RESEARCH_PLAN.md)
- [实际命令日志](logs/commands.jsonl) / [全部新增文件完整地址](ALL_NEW_FILES.absolute.txt)
- [源码SHA](sources/NEW_SOURCE_SHA256SUMS) / [全部交付SHA](SHA256SUMS) / [封口](SEALED.json)

正式抓取程序不得读取或使用交接指令、新实验记录、补充资料及本研究目录。当前明确指定的研究阅读/迁移允许执行；正式抓取继续原有补充视角流程。根策略补丁仅交付未应用，遵守本轮写域边界。

完整历史包含一次未处理异常触发apport本机IPv6探测（socket/bind，无connect）的失败入口；已修正并重验，未删除或改称通过。最终验收没有网络内核调用，模型/完整网络推理、Stage2、抓取评价调用全轮为0。完成后停止，不自动真实采集或GPU研究。
