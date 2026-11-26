# 最小可执行准备（未执行）

仅新增 `run_affinity_contracts.py`，直接调用现有 pytest/isolation 接口；不新增执行框架、不申请编号、不修改当前1506。

顺序：当前1510结束并复核 → 根代理冻结下一调度策略与新来源 → 应用既有4f41候选/8ee9测试并生成固定八核record → 完全相同的新manifest只移除affinity选择键用于收集/执行 → 原50项精确ID/零skip通过 → 原7项新来源资格及seal → 一次完整任务实际CPU/性能对照。

`execution_draft.json` 已包含：runner SHA、50项收集和执行argv、完整八核预算、原7资格的精确argv/请求引用/40秒应用预算/300秒外层预算、seal命令及验收条件。新source与输出路径留待根代理在当前任务结束后冻结，草稿不能直接触发实验。

1503实际依赖复核：selector30有3份audit/92个来源；arrival27有2份/90；node_pipe4有2份/89。三组都未导入process_affinity，当前实际依赖逐字节未变；仅改affinity不要求重新执行这些61项。仍应保留它们原1506执行归属，不能称已在新CPU策略下重跑通过。

43项候选内有真实kernel线程/exec子进程继承，原7项中也有实际从窄继承扩至保留角色CPU的用例；使用单worker完整4..11预算。50项都需实收集，出现skip即未满足本次资格。旧Q1400的47绑定包含process_affinity，必须重新产生同一7项来源资格；它的资格运行保持原2核[8,9]，未调用apply_role，因此这7项不冒充CPU策略执行验收。旧246/200实际依赖未变的证据已在analysis.json，继续保留而非无故整套重跑。

CPU策略还包括全部现存线程绑定；它不是仅“graph多两个核”。parallel方向6个worker仍分别占CPU6..11，不能声称角色间完全无重叠。完整任务必须核对实际角色/线程/sensor/direction回执和路线可比性，再解释速度结果。
