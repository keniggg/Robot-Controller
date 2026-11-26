本次 GEN3（选择代次 3）录制为 `20261012T032110.570728Z_a1a1c737f44d453aa25a5585504da760`。首补视后，接触候选 `9e4f0ab73da260be18b162a8` 通过了当前“接近并闭爪、暂不提升”任务的规划与仿真验收；尚未实际接近或闭爪。本轮结束原因是接触预览未发布为执行计划，网关返回 `CONTACT_PREGRASP_PUBLISHED_PLAN_REQUIRED`。

| 验收项目 | GEN2 证据 | GEN3 实际记录 |
|---|---|---|
| 补视后候选 | 第二站已有双侧测量候选；原候选补偿曲线碰撞 | 首补视后形成可接受接触候选 |
| 接触高度重试 | 提高约 2.581 / 2.779 mm 的两个提案通过路径预检，随后仿真闭爪预载失败 | 首个高度提案提高 2.064774526 mm 后通过；未继续无目的补视 |
| 固定闭爪契约 | 规划实际每侧 fit 余量 0.5 mm，旧闭爪计算却减去每侧 2 mm，目标开口多减 3 mm | schema2 冻结实测宽 32.700438698 mm、每侧 fit 0.5 mm；ROS 开口 33.700440079 mm，仿真闭爪目标 30.700440079 mm，与共享执行计算一致 |
| 仿真闭爪与预载 | 原提案预载失去对向接触或一直未形成对向接触 | 0.8 秒预载后双侧对向接触成立；左右接触力约 0.649 / 0.642 N，法向与夹持轴余弦均接近 1 |
| 仿真提升 | 未通过 | 仍未通过：1024 个提升样本中 952 个缺少双侧接触，物体提升约 0.437 mm；不得记录为提升成功 |
| 真实执行 | 未完成真实闭爪 | 尚未进入接近、闭爪；发布交接被拒绝 |

GEN3 的路径通过不是仅凭末端 IK：同一计划的 MoveIt 预抓取、接近、抓取三阶段均返回可达、碰撞检查与关节限位通过。运行审计还保存了六条连续曲线检查：预抓取命令及预测实测曲线、固定轴接近命令及预测实测曲线、接触名义及预测补偿命令曲线。接触段两条曲线均为 15 段。连续分析几何的范围明确为 Link6/7/8；完整 MoveIt 检查为另一份证据。以上是基于当前实测跟随偏差的计划预检，不能替代运动提交时的实测起点复核，也不是已经执行成功的证明。

MuJoCo 原始响应仍是 `simulation_ok=false`、`contact_success=false`、`lift_success=false`，原因在模拟提升阶段。新客户端将提升前 IK、碰撞和有载对向闭爪分别审核后，以 `MUJOCO_LIFT_DIAGNOSTIC_ONLY` 接受本轮关闭提升的任务；原始失败响应完整保留。这里可记录“仿真闭爪预载通过”，不可写“完整抓取/提升仿真成功”，更不可写“实物夹持成功”。

交接缺口有实际消息证据：ROS bag 于 `1791775377778167009 ns` 记录到该候选的 `/grasp_6d/preview_plan_enriched`，其中已经带有 schema2 开口证据；整个录制没有同计划 ID 的 `/grasp_6d/plan_enriched`。有效执行计划仍为上一补视计划 `5e5b957d927714323404acdc`。规划审计对应 `PREVIEW_READY`、`preview_valid=true`、`valid_plan=false`。因此这次边界失败不能归因于再次碰撞拒绝或闭爪证据不足。

本轮没有实际触发 GEN19 支撑暂时缺测恢复或 GEN18 当前配准失败后的重采三帧恢复，不能将二者标为“已实机验收”。对本录制选择代次 3 的全部 546 条原始 `/perception/unknown/detector_status` 审计：`station_support_gap`、`station_support_gap_recovery`、`pending_current_support` 均为 0；没有 `processing_deadline_pending` 状态。录制状态及检查的 `core.log` 均未出现 `STATION_REGISTRATION_REACQUIRE` 或 `YAW_BOUND_EXCEEDED`。

其中 253 条状态含有通用 `station_compute_recovery`，第一次为 `1791775318936067342 ns` 接收的正常 `ready/tracked` 帧。监视脚本仅因该字段非空便递增 `recovery_frames`；正常站位的父契约延续也会带该字段，它不是支撑缺测或配准超限的触发计数。运动期间 207 条 `observation_measurement_pending` 与之后的 `observation_measurement_requalified` 则是普通到位审核，不能冒充“丢弃失败配准批次后重采三帧”。两项指定恢复仍需以后出现对应真实事件时单独验收。

证据均保存在 SanStand 当前会话 `gen3_analysis/`：`accepted_contact_plan_audit.json`、原始接触预览 `accepted_preview.rosmsg`、完整候选审核、仿真请求与响应，以及 `recovery_trigger_audit.json`。接触验收摘要 SHA256 为 `b61b3e0fef21e9b0eff210c1a97b0fb470ffdbabbf1ca4f9d731c7e806ef335e`。本补充只记录已发生事实，不改变生产逻辑、物理门限或运动授权。
