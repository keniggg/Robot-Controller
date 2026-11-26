# PREPARE 交接窗口实测

1599 的第3次动作已正常终止，补视后的资格事件与 contact_replan 已发生；第4次动作尚未被接收，首个 driver PREPARE 即返回 REFERENCE_PREPARE_NOT_STATIONARY。没有 physical-reference QUIESCE lease 实例，不能把其后检查缺失说成已执行后失败。

1599 physical_reference/events.jsonl 第9739行在 source 1794712971073696205 报 stationary=true/pending_complete=true；第9741行同source的 PREPARE 拒绝，第9742行变 false/false。virtual_feedback.jsonl 第3106行在同source提交 motion_intent=false 的 idle hold；其 SDK words 和 decoded ctrl 与前次完全相同。被发表的 SDK stamp 仍为上次 1794712970973696205，落后100ms。实际 qvel 最大约5.4e-14，未见显著残余运动。

1583成功对应首个 PREPARE 位于第13435行 source 1794709461699357010，较最近 hold commit 第3845行晚34ms；其 SDK stamp 已是该 commit 的1794709461665357010，pending_complete=true。两轮实际hold/SDK words/encoder words完全相同，物理姿态仅浮点末位差；这不证明整次轨迹或输入相同。

绑定的 virtual_execution_reference.cpp 要求 e.sdk_stamp==written_stamp；virtual_execution.commit_written 在真实写入后更新 environment，而 SDK 发布经异步回调进入 endpoint。上述记录支持无变化 hold 的新写入身份先到、SDK消息稍后到的交接窗口。精确调用瞬间的全部 command_velocity/environment 字段没有独立快照，尚未执行确定性复现，因此不把时序相关性单独宣称为 codec 改动的因果证明，也不建议放宽原 stationary 门限。

精确引用、源哈希、相邻原记录和选定后视事件见 FACTS.json。没有执行测试、物理或服务操作，未改旧结果。
