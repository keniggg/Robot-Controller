# SIM-VT-SETTLE-01 原守卫恢复验证

**INITIAL_STATE_RECONSTRUCTION · BLOCKED。ORIGINAL_GUARD_REVALIDATION · BLOCKED。** 原状态在预备开始以前确实跑了原初态门，返回无支撑接触。预备阶段第 17 步触发冻结位移保护，末态不满足独立重建的前置条件。没有创建 `physically_settled_initial_state`、没有进行末态恢复或新时钟重设，也没有把已有承托、未合格末态或上一个试次放行结论转成初态许可。 [上游守卫](../settling/preparation/research_carton_initial.json) · [P2 阻断](../settling/preparation/settling_result.json)

保留独立重建入口的模型、场景、预算状态和轨迹摘要要求。只有完成的合格沉降快照才能调用原 `MotionStage.restore` 复用的完整积分状态导入，随后对实际恢复状态运行原 `mj_forward`、`check_initial` 和 `require_stationary_contact`。参考命令保持原值，完整 qpos/qvel/ctrl 与非时间状态不被人为归零或重映射。本轮该分支 **未执行**。原 1 nm 初态数值穿透要求未调宽。

同一有限工作台、模型、安装契约和历史 FCL 回执经哈希核对。原 FIXTURE-02 的 FCL 结果仍绑定原场景与原申报初态，未作为新的沉降回执。未执行沉降状态的 FCL 重查。原 C++ 契约固定了 carton 的世界变换，后续若实际位姿不同，需要以实际状态和已绑定的安装及工作台不变量重新取得相应检查证据。 [父版身份记录](../audit/fixture_identity.json)
