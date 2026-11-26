# 独立复核：补视首次探索候选与实际启动配置

结论：冻结 request 730 的离线重放已从原先 0 个方向/0 个候选，得到 3 个可搜索方向中尝试 2 个、4 个通过原端点检查的候选，耗时 0.360415448 秒。**这仍不证明完整路径、实际新视角或抓取成功。发现一个实际接入阻塞：最近正式启动日志明确 max_observations=1，而本候选要求至少 2。不能把离线设定的 3 当成现场实际配置。**

本次审查只读现有源码、回执和重放结果，未运行 ROS、设备、pytest 或物理。更早的独立源码审查见 `independent_candidate_static_review.md/json`。本文件只给审查结论，不授予部署或动作权限。

## 源码复核

当前五份候选已包含此前指出的三项修正：合法 v1/单视角不适用配置原样保留；task 在 bootstrap 的真实 gateway 操作之前及 begin 再次校验；已存在 session、后续 view 元数据不能复用首次 completed=0 证明。所选视图的实际 noise 与探索证明重新对账。旧的单侧充分 cap、原样本点数和测量边界、已有接触拒绝不变。后续仍要求原配准、至少 3 个真实新体素和原接触/路径检查。

初始 trigger 来自 request 716、源戳 1795524281099188566；后续求解 preview 是 request 730、源戳 1795524290503631591。二者均为 generation=11/epoch=16/track=g9-t16；selection generation=10 是另一个字段。不得混淆或把新 preview 源戳改写进旧测量证据。

## 保存的离线重放

| 分支 | 可搜索方向 | 尝试方向 | 端点候选 | 秒 |
|---|---:|---:|---:|---:|
| 原规则 | 0 | 0 | 0 | 0.018727818 |
| 候选，显式冻结预算 3 | 3 | 2 | 4 | 0.360415448 |

四个端点的预测新侧面增益分别为 3.2000、3.3319、7.3506、7.5671 mm，仍通过原有效 3 mm 信息增益要求。四项均明确 `complete_path_checked=false`、`whole_arm_collision_checked=false`、`execution_authority=false`，需要真实到位测量。不能写成“4 条路径通过”。来源：

- `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/bilateral_view_recovery_20261125t015448z/search_replay_a01/summary.json`
- `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/bilateral_view_recovery_20261125t015448z/search_replay_a01/original.json`
- `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/bilateral_view_recovery_20261125t015448z/search_replay_a01/candidate.json`

## Gen36 名称、GEN58 和真实观测预算

- `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_gen36_aligned_restart_20261124t103541638200z/core.log` 第 236 行是 `/grasp/unknown_observe_return_max_observations: 1`；第 240 行是 session_version=2。这是本次正式启动日志里的参数，不只是 YAML 默认值。
- 同目录 `core_ros/cc709f32-e7f2-11f1-afec-9d96e5167fc8/roslaunch-ubuntu-7893.log` 首行确实运行 `.runtime/full_latest_gen36_single_observation_20261016.launch`。
- 当前该启动文件第 3 行加载 `src/alicia_grasp_modes/config/minimal_observation_chain.yaml`，后者第 4 行覆盖成 1；`grasp_params.yaml:210` 的 3 不能替代这个有效覆盖。
- 后续手眼切换 `switch_runtime.py:262-263` 只写 `/handeye` 和 `/mujoco_digital_twin/server_url`。`consumer_group.py` 用捕获的原 argv 直接重启六个计算消费者，没有加载 grasp 配置。已检查的后续记录未找到将次数改为 3 的证据；当前服务值尚无法读回。
- `docs/verification/2026-10-21-gen58-real-handoff.md:13` 明确有 GEN58 发布清单及 SHA；该记录真正 selection generation=7（正文 request19）。因此 GEN58 是发布/修复标签，不能解释成 selection 计数。Gen36 旧启动文件名本身也不能证明源码降版，但它实际加载的一次观察限制必须单列处理。

候选不能在 max1 时悄悄增加次数。若拟使用这条多视角首侧探索，需要另行明确批准配置变化；保留原所有次数、时效和停止条件。不部署、不调参。

## 夹爪配置交叉核对

同一启动链 `core.log:15791` 与 `:24153` 保存两次真实补视路径审计的 `gripper_geometry_snapshot`。两份七字段均与本轮 `inputs.json` 完全相同：开口 0.05 m；指盒 [0.0434,0.0286,0.06] m；掌盒 [0.1175,0.155,0.0774] m；单侧宽度余量 0.002 m；fit 0.0005 m；夹持轴 y、手指长度轴 z。启动参数第 308 行 support_clearance=0.003 m，与重放构造值相符。

这证明重放没有采用一套与同一启动链前序记录明显不同的夹爪尺寸；**不能证明 request 730 时所有运行参数均与前序回执完全相同**。失败轮保存的 `unchanged_control_parameters.json` 只含机器人、handeye 和控制端，未保存 `/grasp_6d/remote/gripper_geometry` 完整树。request730 的原 gap 本身直接保存 max_inner_gap=0.05 和 fit=0.0005，与重放一致。完整七字段同请求运行快照仍缺证。

## 剩余边界

1. 已证实的 max1 与候选所需至少2不相符；不能称正式问题已经解决。
2. 最终 `.patch` 需重新生成并对最终源码逐字节重建核对；本次审查时早期 patch 仍是旧文件。
3. 各 agent 的离线测试应按其原始输出报告；本审查未运行测试，不替代运行入口集成证据。
4. 4 个端点候选后续仍须原 MoveIt/连续整臂路径、实际到位新观测与信息增益检查。未执行这些步骤。
5. 历史几轮的前段成功不等于完整抓取；同日早先手眼与最后失败轮也不同，不能把它们当作严格控制变量对照。

全部实际来源与候选 SHA256、参数摘录和逐候选边界见 `review.json`。正式源码和设备状态未改。

## 引用与最终源码再核对

- GEN58 发布清单的正确位置是 `docs/verification/2026-10-21-gen58-real-handoff.md:13`，本说明已修正原行号。
- 当前五份候选 `.py` 的实际 SHA256 与本说明 `review.json` 初次登记值全部一致（5/5），没有以不同版本替代审查对象。
- GEN59 不能只引用其“候选正在验证”段落：`docs/verification/2026-10-22-gen59-observation-pose.md:3` 明确记录“GEN59 已精确安装并通过计算节点单独重载验收”；第16行说明部署修复使用 `min(物体高度,已有另一侧可靠高度跨度)`；第40行列出 installation 和 runtime acceptance 原件位置，第44行起记录对应真实补视结果。由文档最终状态可确认其当时报告为已安装，而不是仍停在候选描述。
- 本次仅按明确路径核对那两份安装/重载原件：当前 SanStand 原位置及 SSD 对应位置均不可见，未声称本轮重新读取/复算了安装原件。确切原件仍可依历史存储索引另查。现有11月3日、11月4日原始审计已直接显示该 cap 在真机计划中生效，作为实际使用的独立佐证；不据此反推10月22日所有发布字节。
