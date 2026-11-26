# 单视角真实短记录：独立研究入口与预检准备

本目录已完成代码准备及新增离线验收。**真实入口默认关闭且没有设备连接/启动能力，本轮没有部署或采集。** 正式抓取继续原有补充视角流程，不得读取或使用本研究目录、交接指令、新实验记录、补充资料。

| 证据阶段 | 结论 |
|---|---|
| 迁移前历史软件 | 原准备版53、接线版102项，历史身份及SHA保留 |
| 上轮迁移后 | 原封口200个版本/用例组合、3个探针，本轮未重跑 |
| 本轮准备后离线 | 新增102个用例及5个命令探针通过；全部模拟/文件检查 |
| 真实 owner / 设备 / 在线性能 | 尚未验证；预检明确 blocked，不是获准采集 |
| 几何与论文创新效果 | 本首段不评价，未宣称通过 |

直接可检查的命令（可从任意工作目录执行，默认仅标准输出）：

```bash
/usr/bin/python3 -I -B /home/zhuyupei/alicia_wa_full/paper_innovation_validation_20261027/followups/fixed_view_pilot_preparation_20261027T124708Z/pilot.py --check-only
```

该命令读取本目录的 pending 计划/契约和 UNKNOWN 证据；预期退出码 **3 = 准备检查完成，但真实采集仍被阻断**。2表示参数/契约无效，78表示路径或文件拒绝；不把3记成程序崩溃或采集成功。没有 `--record`、订阅、设备构造、参数查询、运动或制动入口。已封口后不要使用 `--output` 在本交付继续追加资料；后续新工作另建 followup。

- [待确认计划与停止条件](PENDING_PLAN.md)，建议60次read / 8秒、warmup 0 / analysis 60，仅供确认；30＋150仍pending。
- [实际调用点、owner与数据契约](CALLPOINTS_AND_DATA_CONTRACT.md) / [TF、上下文及规则来源](TF_CONTEXT_RULES.md)。
- [采集前明确阻断项](REMAINING.md) / [接通必须完成的独立研究工作](FUTURE_ATTACHMENT_PLAN.md)。
- [运行与验收README](runs/README.md) / [源码README](src/README.md)，分开保存。
- [路径映射](PATH_MAP.md) / [源码差异](diffs/source_changes.patch) / [原与现SHA矩阵](diffs/source_sha_matrix.json)。
- [实际命令日志](logs/commands.jsonl) / [实际I/O审查](checks/io_summary.json) / [旧资料核验](checks/preservation.json)。
- [全部新增文件完整地址](ALL_NEW_FILES.absolute.txt) / [源码SHA](sources/SOURCE_SHA256SUMS) / [整份交付SHA](SHA256SUMS) / [最终回执](FINAL_RECEIPT.json)。

首轮发现“先达到预算、随后发布丢失仍被算作技术成功”的新模拟入口缺陷；失败证据保留，已修正并通过针对性重验。没有修改旧记录器以掩盖此问题。最终全新测试96项，加完整源事件窗口的6项增量检查，共102项，不能称为102次实物/抓取实验。
