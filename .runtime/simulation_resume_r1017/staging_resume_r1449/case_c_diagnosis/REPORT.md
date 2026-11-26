# C1364 / yaw10deg：首拒归因（只读）

**本例原算法选择了当前视角的直接 contact 方案，没有请求补视。任务在执行入口被“未确认驱动响应只能走 far-field observation 前缀”的契约拒绝；不属于补视运动失败，也不是本轮超时。** 本报告只归因历史首拒，不声称任何修复或抓取成功。

## 最短证据链

| 环节 | 历史实测 |
|---|---|
| 输入 | 实际 MuJoCo RGB-D、SDK 编码器反馈、固定相机安装和源时间；`object_truth_passed=false`。源帧 `1794548606933074134`，反馈夹在 `1794548606867074134` 与 `1794548606967074134`（完整值见 sensor_delivery 原件），送达延迟66ms，源戳未改。|
| 感知/候选 | 本帧 `geometry_ok=true`，32个 tabletop 候选；measured-view preflight 返回false。深度与感知 mask SHA256、425点测量点云 SHA256 均记录在 diagnosis.json。|
| 算法决定 | execution audit 的 `plan_id=1d7d40531534396f90d819e9`、`initial_contact`、`current_view_contact_snapshot`、`observation_motion_performed=false`；序列为 `near_field_contact`。原始预览消息第5行确含 `CONTACT_EXECUTION_PLAN` 和相同 plan_id。|
| 规划通过 | 选中 tabletop #53/v1，`PLAN_READY`、`valid_plan=true`；strict MoveIt 的 collision/joint-limit/IK/planning/reachable 都true，final geometry gate通过，contact precheck success=true。它仍明确 `execution_authorized=false`、`hardware_response_verified=false`，不是物理夹持证明。|
| 响应状态 | start前90ms的实际编码器合同状态仍 `PENDING:COMMAND_SYNCHRONIZED`；295次实际写入均 `motion_intent=false`，属于静止 hold/reference，并没有因果运动响应。|
| 入口拒绝 | 原始 attempt 第15行提交相同plan_id，第16行返回 `ACTUATION_PREFIX_REQUIRES_FAR_FIELD_OBSERVATION`；实际wall8.122ms，源时间2ms。`confirm_actuation_for_observation`调用0次，任务运动未开始。|

主证据：`link_r1362/experiments/gpu_render_task_r1364/physics/production_graph/` 中的 `planning_audit.json.execution`、`observation_preflight.jsonl`、`original_attempt/events.jsonl:5,15,16`、`virtual_feedback.jsonl:593`、`sensor_delivery.jsonl`、`pre_shutdown_snapshot.json`。所有输入路径、大小和SHA256在 diagnosis.json；历史 `runtime_review_r1365/results.json` 原分类与 root_cause_confirmed=false 保留。

## 原源码如何产生不兼容

九份引用源码均逐字节匹配历史 source_manifest_r1341（哈希见 diagnosis.json）：

1. `mode_aware_grasp_runner.py:106` 对 observe_return 同时接受 CONTACT 和 FAR_FIELD；`:315`起完成绑定与执行授权核对后，`:353`提交 start。router `mode_router.py:240`只保留同一选择/plan的执行预约并转发。
2. `observe_return_remote.py:872`起要求没有 tabletop 候选才做 measured-view preflight；`:885`起还保护已存在的有效contact，不把它替换为 observation。该请求有32个候选、最终已有有效contact，保持 initial_contact 符合当前规划策略。
3. `grasp_task_node.py:2530`起要求真实新鲜 `CONFIRMED`；`:2565`允许新鲜PENDING走特定bootstrap；`:3155`却只允许其绑定 FAR_FIELD_OBSERVATION_PLAN。CONTACT在冻结计划、激活任务及执行任何前缀之前就返回本次原文首拒。
4. `observe_return_task.py:256`的双观察器 bootstrap 只针对合法FAR_FIELD计划；本例根本没有进入。`runner_contract.py:488,887`还要求 observation_prefix 的真实测量缺口来源、严格路径与唯一observation stage，不能通过改diagnostic字符串合法化本例contact。
5. 原驱动 `actuation_confirmation.hpp:156,180`只以命令之后同方向的足量编码器变化确认；`:251`同步参考只得到COMMAND_SYNCHRONIZED。静止following或hold写入不是该证明，PENDING本身合理。

因此：局部候选的测量/几何检查和“未确认时不许直接contact”的安全入口分别有意义，但二者之间缺少“已有contact且尚未确认”的启动契约衔接。不能据此删除安全门、伪造CONFIRMED，或把CONTACT伪装成FAR_FIELD。

## 子候选拒绝与本次首拒分开

12个GraspNet返回候选中，9个缺stage profile、3个缺双侧表面证据；32个tabletop候选局部/稳定检查均通过，8个hard recheck通过，首个strict路径通过后即停止比较，剩余未查尾部不应算拒绝。funnel里的 `primary_failure=GRASPNET_STAGE_PROFILE_UNAVAILABLE` 是候选统计标签，不能覆盖已选tabletop路径，更不能作为任务首拒。审阅器所列“未到达补视/再感知/闭合”的后续缺项是入口停止的结果。

任务订阅器内部latest-status没有单独序列化；直接证据是start前90ms的驱动合同状态，task内部“新鲜PENDING且bootstrap eligible”由精确原分支和返回文字反推。不能把这一范围扩大成真机普遍故障已全部查明。

## 一个可证伪的最小后续对照（本轮不执行）

保留原C1364基线。下一独立候选只增加**CONTACT计划入口前显式、真实验证的pre-actuation同步分支**：从同一份严格检查的轨迹与当时静止测量/控制器参考构造小前缀，完整核验原连续关节界限、碰撞及命令/反馈合同，只有实际MuJoCo提交后由原ActuationConfirmation收到同一控制epoch的真实因果方向响应，才进入原contact入口。contact身份/摘要/阶段不变；同步前缀不计作补视，不授予contact权限。

可证伪判据：原界限内没有安全前缀则保持拒绝；实际执行后没有真实方向响应则继续PENDING/拒绝；若真实原确认已成立且源/目标绑定仍正确，入口还返回相同far-field首拒，则本归因不完整。过期状态、方向响应丢失、轨迹/来源摘要变更、target/control epoch变化、越界/碰撞前缀必须继续阻断。此为待独立审阅的候选方向，尚未实现、验证或授权运行；不混入当前性能单变量对照。

本次只写本目录报告；生产/SV源码、参数、服务、历史结果均未改，未启动测试或仿真。
