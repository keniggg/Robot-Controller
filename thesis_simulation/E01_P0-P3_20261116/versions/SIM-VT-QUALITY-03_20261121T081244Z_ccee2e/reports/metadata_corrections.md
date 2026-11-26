# CONTACT-COOBS 来源字段勘误

本表对 Q03 的读取和命名生效。CONTACT-COOBS-01 原件、原始字段、运行状态和验收均按字节保留。

| 原记录位置 | 原字段或标签 | 实际证据 | Q03 口径 |
|---|---|---|---|
| 父版本 `configs/observation_vision.json` 的 `tactile_interface`，`raw/contact_attempt_001/vision/frames.jsonl` 和 `vision_summary.json` 的同名字段 | `NOT_CONNECTED; no synthetic samples injected` | 视觉传输包接口沿用原视觉组件。独立触觉接线在实际接触 worker 内，`tactile/abstract_deliveries.jsonl` 与 `tactile/tactile_summary.json` 记录 6,747 次实际交付、87 个有效非零抽象响应。 | 此字段只用于视觉组件接口说明。历史试次整体具有实际仿真抽象触觉采样和交付。真实硬件连接为 0。 |
| 父版本 `evidence/appearance_policy.json` 的 `kind` 和旧观察 `runtime_scope` | `source1562_noncontact_observation_pilot`，原非接触观察术语 | 这是已封存的来源模板。CONTACT 正式入口绑定 `configs/contact_policy.json`、原生接近与闭合资格，实际记录右侧接触、停闭及反馈。 | ANCESTOR_ONLY。历史模板保留原术语，主序列命名使用“有限接触先导”。 |
| 父版本正式 `configs/contact_policy.json` 中继承的 `runtime_scope` / `sampling_scope` | 来自观察先导的固定双指和旧参考采样语义 | 实际阶段由 `trajectory.jsonl` 的 `phase` 和 `reference_scope` 区分。接近沿用双指固定参考，闭合变化限幅，停闭后同一实际参考锁存。 | 参考适用阶段以实际轨迹和停闭读回为准。 |
| 父版本汇总中的在线候选和合格共观测两套计数 | 候选可能引用尚在时效内的接触前曝光 | `coobservation_summary.json` 与 `exposure_evaluation.csv` 区分 14 个在线候选曝光 ID、13 个接触期采集 ID 和 0 个合格 ID。 | Q03 保持原因果曝光判据，离线回放耗时另计。 |

来源身份由本版本输入清单和父版本 SHA-256 清单对账。CONTACT 正式物理记录来自既有封存。Q03 的重新执行限于离线算法。
