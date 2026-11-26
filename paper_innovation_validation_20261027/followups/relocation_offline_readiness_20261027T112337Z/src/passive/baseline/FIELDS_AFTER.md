# 离线适配后字段状态

|字段|状态|说明|
|---|---|---|
|six_same_capture_planes|离线完成|复用upstream.validate，同源stamp/activation/SDK帧号/像素hash；逐平面capture_id；原生与实际处理后分开|
|K_distortion_units_frames_domains|离线完成|每平面K、畸变、米/单位、光学轴与ROS header分列；数值有效掩码与可观察画布分列；缺域明确unknown|
|SDK_identity_and_time|离线完成|原SDK帧号、时间戳、域、实际fps与宿主源戳含义保留，不推断曝光校准|
|configuration_and_advanced_readback|适配格式完成；真实生产者接入未完成|配置值与同次owner读回分列；高级JSON保留原字节/文件SHA及独立语义SHA；无证据unknown|
|filter_owner_epoch_reset_qualification|适配格式完成；真实生产者接入未完成|evidence.py校验capture/SDK帧号绑定；资格按已有同读regional证据保存；不由activation推断epoch，不执行reset|
|all_input_drop_write_counts|观察端离线完成；源端接入未完成|有限队列溢出、孤立/重复消息、坏绑定、写失败全部记账；ProducerJournal接收接受/拒绝/read_error/发布drop；源计数不由已写帧数推断|
|file_hash_and_seal|离线完成|复用原Writer排他写与读回SHA；逐帧manifest、会话manifest与SEALED独立核验；写失败无成功封口|
|budget_30_150|保持待确认|不自动使用180；原提案只保留建议，真实入口在确认前返回NOT_STARTED；模拟小预算不是实际预算|
|same_input_comparison|保留契约|只记录/校验冻结输入；未调用任何比较模型、Stage2或抓取评价器|
|live_context_and_performance|未完成|未来观察入口还需接回原采集器TF/实际反馈/连续命令等伴随证据，并验证实时吞吐/反馈/UI预算；本次不运行该入口|
