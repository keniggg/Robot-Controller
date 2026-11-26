持续授权操作包装器（隔离候选）

每次调用仍仅执行一轮，不包含自动循环。省略 `--continuation-authorization` 时保留原单轮路径；新增参数只改变授权来源与轮次消费，原 runner、选择递增一次、预热、双 ACK、姿态核验、期限、模式参数快照均保留。

持续授权 JSON 位于外盘独立目录，字段如下。真实持续消息没有平台 ID，必须保留 null；本地 record_id 不能冒充平台 ID。

```json
{
  "version": 1,
  "authorization_id": "unique-local-session-id",
  "scope": "observe_return_until_physical_grasp_success",
  "issued_ns": 0,
  "confirmation_source": {
    "source": "actual_user_message",
    "text": "你一直进行处理，直到成功抓取",
    "received_at": "actual locally recorded receipt time",
    "received_at_kind": "locally_recorded_receipt_time",
    "local_record_id": "actual local message record id",
    "platform_message_id": null
  },
  "original_hands_clear_receipt": {"path": "absolute historical receipt path", "sha256": "actual SHA"}
}
```

同目录 `control.json` 为 `{version:1, authorization_id:同上, state:"active", revision:1}`。操作员通过 helper 的 `set_control(path, "paused"|"active"|"revoked"|"completed")` 原子修改；revoked/completed 不可恢复。暂停、撤销阻断下一次选择与尚未通过最终授权提交点的 runner，不能替代已提交动作的现有取消/停止流程。最后 runtime check 与 ledger 提交共持短 control.lock，和 set_control 线性排序。该提交点在单次 pipe 写入之前；提交后即使 pipe 尚未发送，pause 也只影响未来轮次，不能宣称取消该已提交轮次。receipt 记录提交 selection、时间和 control revision；不把锁持到整轮结束。实物成功须由原验收流程确认，再置 completed；runner 返回 0 不等于本工具宣称实物成功。

每轮新的 `--session-dir` 含 `operator_observation.json` 和 `preflight.json`。观察者必须先检查新图像与当前环境，不能自动根据持续原文填入手清或同物体结论。字段：

- `version:1`, 唯一 `observation_id`, `new_user_confirmation_claimed:false`。
- `same_target_observed:true`, `target_visible:true`。
- `hands_clear_basis.prior_explicit_user_reply_id` 指向原真实手清回执；`current_image_review_no_conflicting_hand_in_motion_area:true` 表示本轮实际画面复核未发现冲突，不声称画面覆盖全部活动范围。有冲突、遮挡而无法判断或身份不明确时不得置 true。
- `captured_ns`, `assessed_ns`, `valid_until_ns`：本轮操作员观察有效窗口。`valid_until_ns` 由操作流程明确给出，包装器不续期，也不修改任何 ROS 计划/阶段期限。
- `image:{path,sha256,source_stamp_ns}`；图像源在采集时不超过原 0.8 秒门。
- `preflight:{path,sha256}` 固定指向本 session/preflight.json；需含 `receipt_ns==captured_ns`, `image_stamp_ns`, `epoch_ns`，及 `topics["/alicia_d/accepted_joint_states"]={stamp_ns,frame_id:"sdk_measured",names,positions}`。采集时 SDK 年龄不超过原 0.2 秒。
- `readiness:{path,sha256}` 指向本轮完整只读 readiness 结果。既有来源 SHA、部署进程、完整模式配置验证不得省略；结果需 passed/source_matches_operational_release/deployment_processes_unchanged 为 true、sample_count>=20、epoch 匹配、空间通过，且不得执行动作或查询温度。包装器继续原样另存 `/unknown_perception`、`/grasp`、`/grasp_6d/remote/multiview` 完整参数快照。

采集必须在此次持续授权之后，readiness 在采集之后，画面复核在 readiness 之后。每轮消费新 observation_id/递增 captured_ns，不以旧图像新建 record 冒充新观察。释放前所有绑定文件 SHA 重查；实时只读缓存检查 task、router、手臂和夹爪两 action 空闲，selection 精确匹配、SDK 年龄/姿态和 control epoch 保持。缓存缺失、陈旧反馈或变化均拒绝。task 为事件锁存状态，选择前显式重新订阅取得当前锁存；两 action 为默认 5 Hz 心跳，接收时间和 source stamp 均不能超过 2 秒。最终释放无阻塞等待，采用原双 ACK 等待已核验的精确 commit status，避免另一订阅回调延迟导致误用旧代。超过空闲缓存新鲜度时关闭本轮，不续期原选择期限。

同授权 `attempt.lock` 非阻塞排他锁覆盖整次 launcher；ledger 原子写入并 fsync 后才独占创建 record claim。任何异常都不返还已消费 attempt。新一轮必须新 record/新观察，前轮录制 manifest complete/recorder_closed 与 outcome bag_closed 必须均成立。包装器不存在后台重试、自动 lift、温度查询或关节失能路径。

实际命令仍由主代理准备新录制并核验；本候选未创建真实持续授权文件、未部署、未执行任何轮次。
