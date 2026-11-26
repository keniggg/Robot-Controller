# 一次补视与统一抓取链

最新检查点（2026-10-17 当地／10-18 UTC，GEN43 已部署并完成一次实测）：完整 r2 真实8258/8258、0失败／错误／跳过，288文件／1036来源，46专项通过；release108ce467…及四消费者重载＋七进程保留、finalization均通过。本轮G43已完成一次补视、9份SDK到位稳定、三新源双端资格、同目标配准与接触计划5c6b13b03534529f4ea083be接纳，已实际到达近场预抓取；随后实测对称开口检查失败，49.8mm开口需覆盖52.625787mm，欠2.825787mm，未进入后续接近或闭爪。首因是预抓取实测残差使固定包络相对夹爪偏心，非视觉丢失或盒不确定度突然增加。详见文末“GEN43 实际部署、最小交接完成与预抓取开口失败”。

最新运行边界：用户“完成完整回归后直接开始抓取任务”已覆盖此前回归后暂停，原持续授权继续有效。本轮启动使用新鲜现场／SDK／同目标／路径核验，control已由paused49恢复active50；失败后已恢复上位机手动、generation3，任务与动作inactive。GEN43为实际运行版本，不再沿用前文“尚未部署”的阶段性描述。当前只继续失败定位，不能把已完成交接、预抓取到位或软件全绿写成夹持成功；再次运动仍需按当前现场和机器人状态重新核验。

效率与视频补记：双进程有限试跑496/496通过，墙时114.901秒；同批历史case计时合计268.620秒，属于非同步对照，尚无并行完整回归。用户本轮视频与资源优化要求已保存；当前8258完整验收仍是此前串行r2，实测预抓取开口失败与待修复结论保持。详见文末同名新节。

八worker后续：可配置并行pilot已20文件／1414项全部通过，124.4436秒，平均6.701核；同批历史665.410秒为非同期对照，表观5.35倍。仍未执行parallel full，8258项完整发布依据保持此前串行r2；旧两worker试跑、用户视频和实物预抓取失败均保留。详见文末“GEN43 八worker有限试跑与资源利用后续”。

## 范围与当前结论

2026-10-16 用户要求优先稳定一次补视到抓取执行的交接。当前视角有充分证据、开口合适且路径可行时，`observe_return` 直接进入原接触计划执行流程；只有关键接触面或尺寸证据缺失时才进行一次补视。补视之后继续使用同一套接触规划、计划冻结、接近和闭爪流程。

未完成的 GEN34 第二精度补视改动已逐字节保存在项目 `.runtime/gen34_deferred_second_view_20261016/`，活动源码恢复到已部署的 GEN33 基线后开展 GEN35。归档回执位于 SanStand 当前 ROS 会话的 `verification/gen35_scope_transition_r1/result.json`。GEN34 的局部测试不代表完整链路通过，未部署。

原实测记录 `20261016T103326.181919Z_515e06336cbb4a4799e6adfb9277b5cb` 中，一次观察运动、SDK 到位稳定、三帧新测量、同目标站位确认与配准均已完成。随后接触规划未产生通过开口检查的计划，尚未进入接近或闭爪。最终失败之后出现的 `TARGET_LOST` 不能改写这个首因。名义盒形所需开口约 47.14 mm；原抓取中心的最大单侧伸出约 26.63 mm，对称开口约需 53.26 mm。即使理想重新居中，完整规划包络计入余量后仍约需 50.20 mm，超出 50 mm 上限；本次链路修复不删除包络、不放宽物理检查，也不将这份历史失败记为成功。

## 唯一推进者与交接契约

沿用 `ModeAwareGraspTaskNode` / `ObserveReturnTask` 作为任务推进者。感知、远程规划和网关返回证据或执行回执，不能自行开始下一次观察。以下是现有方法的阶段映射，不增加另一套独立运动状态机。

| 阶段 | 输入及完成条件 | 输出与确认回执 | 未完成时的恢复位置 |
|---|---|---|---|
| 当前视角规划 | 当前目标测量；证据、开口、完整路径检查通过 | 同一目标的 `CONTACT_EXECUTION_PLAN` 与审计；任务接纳后走原执行器 | 缺关键视觉信息才请求一次观察；几何不适配保留具体原因 |
| 观察运动 | 任务冻结的观察计划、控制权、新鲜机器人状态及路径检查 | 严格网关提交与 action 结果；按计划/请求身份去重 | 等原回执；失败停在当前站位，重复请求不提交第二次运动 |
| 到位稳定 | action 完成后真实 SDK 关节反馈 | `_observation_measurement_finish` 的稳定窗口、arrival 时间 | 在原有限期限内等待稳定，不把 action 成功等同到位 |
| 采集新数据 | arrival 后 RGB-D、目标掩码及对应相机/机器人状态 | 原 measurement lease 下三帧源时间；producer/remote 各自回执 | 暂无新帧在原期限内等待或原位重新采集 |
| 同目标确认 | selection、session、target epoch/track 与新测量 | producer、remote 回执绑定相同请求与相同三帧源 | 真实目标变化或控制权撤销终止；迟到旧请求不覆盖新状态 |
| 配准融合 | 保留的历史表面与当前新源，同一目标及源归属 | 配准结果、融合源列表及证据；任务进入 `contact_replan` | 计算未完成有界等待；历史数据可继续计算，不因等待清空 |
| 生成抓取计划 | 融合结果、当前几何、夹爪与路径约束 | remote 生成接触计划、审计引用、preview | 当前几何过期原位重采或局部重规划；不据此增加观察次数 |
| 任务接纳 | 同 phase/request/target 的计划及匹配审计 | `_before_near_field_contact_freeze`、冻结计划与冻结通知 | 等匹配审计；旧消息不撤销已接纳的新结果，当前真实无效信息仍阻断 |
| 提交执行 | 新鲜目标测量、当前 SDK 状态、原控制权及重新核对的路径 | 原执行器的计划绑定验证、网关提交/完成回执 | 过期只退回相应重采/局部规划阶段；碰撞、目标变化、撤权阻止动作 |
| 接近闭爪 | 冻结接触计划、接近结果与原闭爪检查 | 实际 action 与 SDK 回执；夹持成功另需实物/触觉证据 | 未确认夹持不写成成功；不自动抬升 |

统一关联键沿用现有 selection generation/stamp、session ID、target epoch/track、view index、measurement request/lease、near-field phase、plan ID/digest。保留源时间和接收时间，不能以接收时间把旧图像或旧计划变成新证据。完成的计算结果和提交动作的有效权限分别保存；保留历史结果不延长提交期限。

## 最小运行配置

`src/alicia_grasp_modes/config/minimal_observation_chain.yaml` 只把现有观察次数配置设为 1。配置须在任务空闲时加载至 `/grasp`，纳入部署配置快照并读回核验。源码文件存在不代表运行参数已改变。恢复多次观察必须作为后续独立验证，不自动恢复。

GEN33 已验证可达的观察轨迹终点为 `[-1.9313074820, -0.2640896384, 0.7475404721, -0.1932409709, -1.0501853225, 0.0125440228]` rad。它仅是原实验的可复核参考，可作为相同场景下重新规划的种子；每次仍须核对实际目标、当前起点和路径，不能重放旧轨迹权限。

## 验证与事件记录

每个修复先保留可复现失败，再用真实任务/感知/规划方法串联回放验证。设备、SDK 提供者及 MoveIt 服务可在离线测试中使用明确标识的无动作替身；不能将被测接纳或闭爪检查替换成恒成功。模拟到闭爪边界不证明实际夹持。

回放至少覆盖：正常顺序、延迟新帧、延迟审计/回执、乱序 preview、qualified 之后迟到 pending、重复请求、真实目标变化、控制权撤销和过期提交。对原实测开口不足记录必须仍然拒绝执行。记录首个未交接阶段，并区分生产者没有产出、传输未证实、消费者拒绝以及后续覆盖；只在 bag 中看见消息不能证明消费者已接纳。

完整源码回归、独立评审和重复实物进入抓取阶段是不同验证层。各层结果均写入 SanStand；没有实际证据时保持“待验证”，不以函数测试替代整轮成功。


## GEN35 任务事件与回溯接口

`/grasp/task_event` 是任务节点在发布原 `GraspState` 后追加的只读事件。既有 start 槽位成功保留时分配 `task_run_id`，同一 selection 下重试也使用新编号；重复 start 被原逻辑拒绝，不产生新运行编号。每次状态事件带递增 `event_seq`，原状态的 stamp/frame/state/stage/active/success/message 完整镜像，另绑定本任务已有的 selection、session、target epoch/track、view、measurement request/lease、phase 和冻结计划。尚未绑定的字段明确为 null，不从最新 foreign preview 补齐。终态发布后才清除本次运行；事件发布失败不改变原动作或状态流程。

事件不是执行权限，`authority=diagnostic_only`、`execution_authorized=false`。感知/规划/执行器沿用原请求及计划身份，通过任务事件映射到运行编号；没有给历史数据新增有效期。新 recorder 同时被动订阅该事件与 hand action goal/result/status，保留实际接近与闭爪交接证据。

封口记录可用 `src/alicia_grasp_modes/tools/inspect_recorded_task_chain.py --record <记录目录> --output <新的SanStand目录>` 索引，若同一 selection 有多次 task run，显式指定 `--task-run-id`；未指定时报告歧义，不猜测首终态。索引先后核验原 manifest 与文件 SHA，区分源时间、录制时间、已发布与已被消费者确认。原 `GraspState` 与事件按完整原字段精确联结；同 stamp 的事件按本任务 event_seq 排序。旧录制没有运行编号时保留时间窗口归属的局限，不伪造精确归属。

截至本次离线检查，task_event 与原 start/state/交接相关回归 607/607 通过，索引测试 43/43 通过。最终 parser 对原 GEN33 封口记录再次只读索引，首断仍为 `contact_plan / not_produced_recorded_rejection / NEAR_FIELD_NO_HARD_SAFE_CANDIDATE`，并明确 `incorrect_rejection_proven=false`；证据为当前 C `verification/gen35_actual_chain_index_r5/result.json`。记录索引不等同于端到端算法回放；完整回归、部署及实物验证仍须后续独立结论。


## 整链回放封口，完整回归启动

最终 `test_gen35_minimal_chain_replay.py` 9/9 项通过，源码 SHA `87dd714ced730b9b949d5f0644ad34a661f1ceb7cd536635821df4bdfea61b9d`，回执 C `verification/gen35_minimal_chain_replay_r36/result.json`，独立审查 C `verification/gen35_chain_independent_review_r1/review.json`。真实 base 任务执行主循环运行在 Mode task 实例上，由原 hooks 推进观察、SDK 稳定窗口、三帧新测量、同目标确认、融合深度、配准、盒形推断、计划及文件审计、接纳冻结、双参与者 prepare/retire、接近和闭爪前检查。正常与两种延迟/乱序/重复场景均只有一次观察提交、三段接触动作、一次计划冻结和一次模拟闭爪，终态 `GRASP_HOLD_UNVERIFIED`；同源几何冲突负例只完成观察，未冻结接触计划、未接触运动或闭爪。

该主循环从已绑定观察计划/会话开始，未覆盖初始候选搜索与 origin capture。SDK、FK、MoveIt、MuJoCo 和设备服务明确模拟，不证明现场路径或实物夹持。分段辅助测试的模拟稳定回执不作为主链证明；最终主循环使用原稳定窗口检查和原融合快照准备，6644 个有效深度点，源年龄约 0.1 秒。早期开发回放曾误访问模拟服务，r15 留有 12 条 PLAN_STALE 响应，不能宣称那批完全离线；r13/r14 没有同等完整次数证据。最终版本增加未模拟网络/RPC 即失败的隔离，完整限制见 r36 原回执。

原 GEN33 失败数据另通过当前真实候选生成路径重算：2265 个实测点不变，1 个提案、0 个可执行候选，开口包络约 50.198906610 mm，仍超过 50 mm；见 C `verification/gen35_recorded_failure_replay_r2/result.json`。此限定回放未重建历史逐体素配准与源准入，不等于整轮任务回放，也不把两个异步回调缺陷写成这份历史失败的原因。

完整组合回归已按 N22 `verification/gen35_scope_r1.json` 启动，1001 份来源、256 个测试文件；原 252 文件的 7483 项测试全部保留，新增 4 文件、87 项。当前完整结果尚未封口，GEN35 未部署，一次观察参数尚未加载，未启动本轮实物动作。


## GEN35 完整回归、部署与首次实测结果

完整组合回归已封口：1001 份来源、256 个测试文件，7570/7570 项通过，0 失败、0 错误、0 跳过。原 252 文件的 7483 项保留不变；新增 87 项包含交接回调、任务事件、记录索引与整链回放。结果为 N22 `verification/gen35_combined_r1/result.json`（SHA `9db7fa8ce83efb1ebecc7b57ba69893dbeb92a2706b1d139d69d5d53a0db5067`），最终独立审查 C `verification/gen35_final_independent_review_r1/review.json`。GEN35 已部署，仅重载任务节点，其他十个进程身份保持；一次补视参数已读回为 1，见 C `gen35_runtime_deployment.json` 和 `gen35_deployment_finalization.json`。这些后续结果替代上文“回归中/未部署”的阶段性状态。

用户确认停止操作并移开双手/前臂后，再采启动画面并核对当前机器人状态，完成一次实际尝试：`grasp_records/20261016T121453.757769Z_87f1feb8ab9847419f85b9ab3d7237fb`。该记录已封口为失败，task_run_id 为 `bd785d355de64b3aa41b86a071c61d57`，selection generation=7，策略仍为 `observe_return`。11 条递增任务事件均与原任务状态精确联结。一次观察运动、真实 SDK 到位稳定、三帧新数据与双参与者确认已完成，进入 contact_replan；但本轮规划审计 selected=null，12 个 learned 候选局部检查全拒，tabletop 提案为 0，严格路径 preview 尚未进入。首个未交接环节为接触计划生产端，没有证据证明已成功生成的计划被消费端误拒绝或被后续状态覆盖。后来的 TARGET_LOST 不替代首因。

本轮未进入接触、闭爪或抬升：任务阶段、SDK 夹爪反馈不变、242 条空 hand status 与无冻结/retire 消息共同支持这一结论，不仅依据 goal 话题缺失。通用索引 C `verification/gen35_actual_attempt1_chain_index_r1/result.json`；独立逐消息审查 C `verification/gen35_actual_attempt1_chain_review_r1/result.json`（SHA `864c5bc80cf09c24141dbdfdeaf7a0b1f82806f67a8003430d52b2ce3c8cb9ce`）。几何拒绝的正确性需单独检查，索引本身不证明门限合理。

随后任务已退出并恢复手动；C `gen35_attempt1_idle_final_r1/result.json` 核实任务 inactive、无动作活动、20 份 SDK 样本、末份新鲜且部署源码一致（该次未传 compare，不单独证明采样窗口稳定）。末次空闲姿态与录制结束时的观察姿态不同，变化来源仍在核对，未将其推定为用户操作或自动回原位；本轮没有再次启动运动。当前待办是核查接触提案的开口误差预算及这段姿态变化，再决定局部修复，不增加观察次数。离线整链通过不等于实物抓取成功。


## 首次实测的具体几何拒绝与姿态来源

本次配准完成：738 内点、重叠约 0.806、RMSE 约 0.792 mm。盒形 v1 的窄边名义宽 40.426775 mm；不确定性 8.166579 mm 已含偏航投影增宽及两侧边缘定位预算，再加每侧 0.5 mm fit，所需开口 49.593354 mm，距 50 mm 上限剩 0.406646 mm。旧 v1 政策另要求剩余开口至少 max(固定 2 mm, 同一 8.166579 mm 不确定性)，因此在提案产生前拒绝。这里存在同一 U 作为额外经验储备的重复使用；固定 2 mm 也属于软件净空约定，不能把此拒绝等同于硬件绝对不可抓。只删第二份 U 仍会被固定 2 mm 条件拒绝。严格路径尚未运行，不能反向声称计划已经可执行。证据：C `verification/gen35_actual_attempt1_geometry_r1/result.json` 与 `verification/gen35_precision_contract_review_r1/result.json`。

同帧路由对照已逐字节绑定原 RGB/depth/mask 与 2386 个实测点，公开 v1 入口重算模型 SHA 与原审计完全一致。v1 成功确实立即返回，没有调用现有 v2 外轮廓路径；但用同一输入直接调用现有 outer_fallback=True 也失败，未生成 v2 模型。因此不能把本轮归因为“已存在合格 v2 结果未交接”。报告 C `verification/gen35_actual_attempt1_box_routes_r2/result.json`。r1 的 CameraInfo 录制假设失败单独保留，不写成算法结果。

现有定位保护有明确边界：图像新鲜、ICP 配准与指垫高度检查不等同于全部横向定位误差已覆盖。未因数值 49.59 < 50 就删除检查或启动运动，生产源码及运行阈值均保持 GEN35。后续先分析当前手动调整后的原位数据，判断能否用已有方法形成更好的输入；不追加自动观察次数。

姿态变化来源已查清到命令通道：录制末 SDK 与 joint_states 仍在补视终点；1792152966.345 秒切手动时 driver 保留原 SDK hold，约 12 秒后才出现 gui_direct 的 edited_index 命令。保留 18 条节流日志（非全部命令数量）至 1792153021.047 秒，末目标与空闲实测六轴均差小于 0.5 度。证据支持后续上位机直控命令导致姿态变化，不指定具体操作者；未发现失败自动回原位。C `verification/gen35_actual_attempt1_pose_provenance_r1/result.json` 绑定原 bag、helper、代码及有限非温度日志摘录。

随后 C `gen35_attempt1_idle_pose_recheck_r1/result.json` 显式 compare 前次姿态，20 个新样本最大关节差 0，任务 inactive、手动、无活动 action，1001 份部署来源仍一致。这份补充证据支持当前窗口稳定，不追溯宣称前次无 compare 的 20 个样本已经核过稳定。


## 用户暂停（本轮结束状态）

用户在选择现场验证对象的问题中明确回复“先暂停”。持续授权控制已设为 paused、revision=40；停止后续修复、分析、回归、部署与新抓取。换更窄盒子的建议尚未被选择，不将沉默或暂停当作同意。

暂停前新姿态的单帧原生分割取得唯一中心候选，RGB 精化掩码 5822 像素，677 像素缺有效深度；几何估计 1339 点、约 57.058×37.581×20.939 mm。v1 因四边/角支持不足失败，原公共入口继续调用 v2 后也未产生合格盒形，因此没有 inferred 提案或路径检查。该结果仅为单帧输入诊断，不是三帧准入、完整接触链或执行许可。C `verification/gen35_current_pose_geometry_r1/result.json` 已封存，生产代码与运行门限没有因本次分析改变。

暂停后的只读检查 C `gen35_user_pause_idle_r1/result.json`：手动、任务 FAILED/inactive、无活动 action，20 个新 SDK 样本对比前次姿态最大差 0，1001 份部署源码仍一致。暂停请求与进度回执在 C `gen35_user_pause_r1/`。本轮实物抓取尚未成功，待用户唤醒后继续未完成工作。

## 恢复离线源码处理：误差预算去重，验证待外盘恢复

用户随后明确要求“继续离线处理，我关掉了所有硬件串口”。本次只恢复离线源码工作。SanStand 未挂载，原失败记录与外盘验证输出目录不可用；未运行回放或测试，未将实验及运行日志改写到系统盘，未启动 ROS 或硬件通信。外盘文档镜像也尚未更新。抓取控制继续保持暂停，本次指令不恢复实物执行。

修改前已逐一读取项目 `.runtime/gen35_baseline_source/manifest.json` 中 1001 份来源，活动代码与已保存 GEN35 来源完全一致。现仅修改共享开口预算函数及其对应测试：

- `gripper_geometry.inferred_box_precision_reserve` 对合格 v1/v2 都返回现有配置净空；U 已在 `required = nominal + U + 2*fit` 中完整计入，不再对 v1 额外要求同一 U。2 mm 软件净空政策、50 mm 上限、偏航最坏投影、命令中心偏移与完整包络检查保留。此变更不证明实际横向定位误差已被覆盖。
- 更新 `test_gen31_box_precision_budget.py` 的旧 v1 extra-U 断言；新增 `test_gen36_inferred_aperture_budget.py` 的 6 项参数化边界用例，含两种 fit 下 `reserve < remaining < U` 的旧代码拒绝区间、净空不足和中心位移阴性。使用 0.406646 mm 剩余量的用例是合成场景，与实测只有数值相同，不是原失败记录回放。
- 对这三份文件作了内存 AST 语法检查，并完成独立静态审查；尚未运行任何新测试。GEN35 的 7570 项通过仅属于原封版，不能转用于这次源码变更。新修改未部署。

外盘恢复后的验证顺序：先运行新增边界与现有推断接触/包络/证据传输测试，再重放 GEN35 和 GEN33 原失败记录，随后运行原最小链的延迟、乱序、重复端到端回放与完整组合回归。原 GEN35 只剩约 0.407 mm，仍未满足 2 mm 净空；原 GEN33 union 包络超过 50 mm，均应维持拒绝。源码、测试与上述预期已保存；实际验证结论须由新回执确认。

此次静态审查另保留三个后续事项，尚未修复或运行复现：

1. 到站确认读取 `latest_obj` 的精确 ACK 源；基础对象回调可用旧正检测覆盖较新对象。现有 GEN35 端到端用例只在 remote 四通道换序，任务侧始终先 object 后 ACK。应注入“第三帧对象 → 仍有效的旧正检测 → 合格 ACK”，验证是否触发 `OBSERVATION_MEASUREMENT_TASK_SOURCE_MISSING`。这是静态可达路径，不能写成历史实测原因；恢复时必须保留对真实目标变化和当前失效消息的阻断。
2. `station_task_feedback_stale` 目前经永久 retire 记为 `TARGET_LOST`；需要在原截止时间内区分反馈等待和真实目标变化，再设计局部恢复，不能吞掉异常后直接执行。
3. 最终 fresh FK 的接触 evaluator 核对指垫 X/Z 与支撑净空，冻结证据复算的是规划姿态；尚未对实际 jaw 横向位移重算完整开口包络。它不能作为此次去重后真实定位精度已解决的证据。

关于“重复 measurement request 会撤销 lease”的初步静态推断已撤回：parser 抛错发生在 request 赋值之前，实际只记录警告；请求和 unknown ACK 均为 latched，任务也保留 ACK 缓存。没有据此增加补丁。


## GEN36 离线验证后再次暂停，尚未全重启

外盘接回后，开口及接触证据 focus 的实际 pytest 149/149 项通过，0 fail/error/skip，记录的 Python 网络边界尝试为 0。原汇总因 pytest 单包 rootdir 的 XML 相对路径而 scope_complete=false；随后对 149 个案例按显式 scope 作唯一后缀映射并另封 `verification/gen36_aperture_focus_verified_r1/result.json`，没有修改原结果、没有重跑或伪造案例。完整回归工具已固定 rootdir，后续还加入 CPython 物理设备 open 审计；该审计不覆盖所有 C SDK 行为，测试仍须使用原惰性设备替身。普通临时输出与日志/回执在外盘；原基线用于 inode/hardlink 测试的 RAM `/dev/shm` fixture 单列保留。

任务旧正检测覆盖到站确认帧的问题已在原主链离线复现：一次观察已完成，但最终为 `OBSERVATION_MEASUREMENT_TASK_SOURCE_MISSING`，未进入接触/闭爪，见 `verification/gen36_task_object_order_before_r1/`。这是新故障注入的结论，不是对历史实测原因的改写。后续修复、新正负例及原失败记录回放是否完成，以本次暂停 `gen36_user_pause_r1/checkpoint.json` 保存的源码和已存在回执为准，不将中断工作记作验证通过。

用户随后明确要求重新启动各节点和上位机，已准备新全冷启动、一次补视、手动、温度查询关闭的入口及独立审查草稿；实际启动尚未发起。用户再次回复“先暂停”，持续抓取控制更新为 paused/revision41，已停止后续修改、测试、封版与启动。新会话目录只有准备记录，没有 cold_start_claim。当前未启动本轮机械臂动作；全回归、最终审查、发布封版和全部节点/GUI重启仍待完成。启动 helper 当前绑定旧 revision40，恢复后须按当时指令重新绑定并重审，不能直接运行旧准备命令。


## GEN36 本次恢复：交接修复已过专项回放，完整回归重跑中

用户在再次暂停后回复“继续处理”，恢复离线处理及此前明确要求的各节点/上位机全重启准备；持续抓取控制仍为 paused/revision41，本次不恢复自动抓取。后续冷启动新会话 D 为外盘 `ros_log/full_latest_gen36_restart_20261017T012037Z/`（目录使用 UTC 时间，用户当地仍为 10 月 16 日）。本文原先“绑定旧 revision40”的启动准备已按此次恢复改为 paused41 并重新审查，未直接使用旧准备命令。

本轮生产修复只涉及共享开口预算和任务的补视测量回调：U 已在所需开口中完整计入，不再重复作为额外经验储备；原 2 mm 配置净空、50 mm 上限、最坏偏航、命令中心偏移、完整包络和路径检查保留。当前 requalifying 租约内，经过原请求/计划/selection/epoch/目标关联验证的旧正检测，不再覆盖仍新鲜的到站测量；不更新所保留帧的源时间、接收时间或截止时间。当前负检测、真实目标变化、同源内容冲突、撤权、到期和不属于本观察的输入仍阻止执行。没有增加观察次数、算法或运行门限。

开口与接触证据 focus 的 149 个实际案例全部通过，XML 路径唯一归属修正单独封存于 C `verification/gen36_aperture_focus_verified_r1/result.json`。原 GEN35 主链 9 例及新增 12 例共 21/21 通过，封口 C `verification/gen36_task_object_order_seal_r1/result.json`（SHA `dba8d85955d4dabcf12fc0a07728a10bd5b204d4c48c668b293f97b9b210f21b`）。受控乱序先确实复现 `OBSERVATION_MEASUREMENT_TASK_SOURCE_MISSING`；修复后的正例只有一次观察、一次冻结、三段接触与一次模拟闭爪，失效例均无接触/闭爪。回放从已绑定观察计划开始，设备、SDK/FK 和运动服务为明确替身，不证明初始搜索、现场路径或实物夹持，也不把该受控缺陷追认为历史实测首因。

两份历史数据经真实候选生产与接触 evaluator 重算仍正确拒绝，见 C `verification/gen36_recorded_negative_r3/result.json`：GEN35 原模型所需开口 49.593354 mm，剩余约 0.406646 mm，仍小于保留的 2 mm 政策；GEN33 规范重建模型的最小 union 包络约 50.198907 mm，超过 50 mm。该回放没有重建原逐体素配准、完整状态机或现场路径，不写成端到端实测结果。

完整组合 r1 收集 7588 项、258 个测试文件、1003 份来源，最终为 7579 通过/9 失败，结果 C `verification/gen36_combined_r1/result.json` 完整保留。9 例均为旧测试通过 __new__ 创建对象但未显式设置计划有效期，触碰 ROS 参数 RPC，被新严格网络 guard 拦下；没有成功接通的证据，不能称这轮零边界尝试。单文件重跑 r2 又揭出一处同类遗漏，440 通过/1 失败。最终仅在同一旧测试文件的六处 fixture 显式设置原默认 30 秒，未改任何断言、参数化、生产 gate 或网络/设备拦截。r3 单文件 441/441 通过且记录的边界尝试为 0。失败诊断、最终六行差异和 checkpoint 见 C `gen36_combined_r1_followup_r1/`。现在全量 r2 正在 C `verification/gen36_combined_r2/` 运行；新结果封口前，不宣称全量通过。

全量启动配置只读解析及冷启动预检已通过，证据 D `launch_configuration_check_r1/`、`cold_start_preflight_r1/`；原 ROS 栈已不存在，驱动别名和相机已被系统识别。此检查点尚未创建 cold_start_claim、未派发启动、未运行新节点或抓取。后续必须先通过完整回归、最终独立审查和源码封版，再全量启动；启动保留原驱动正向使能配置，不能把“没有抓取轨迹”写成“没有任何串口命令”。启动后的手动空闲、反馈、控制器、GUI 和新进程归属须另有实际回执。

仍未完成：真实 fresh FK 的夹爪横向位移尚未用于完整开口包络重算；任务侧 station_task_feedback_stale 仍会永久 retire 并归并 TARGET_LOST。后者的只读后续方案保存在 D `pending_feedback_wait_design.json`，明确沿用原双时钟截止与原准入/恢复证据，不因等待延长任务，不凭一条 SDK 帧恢复过期几何；该方案未实现、未测试。最小链尚未在重复实物实验中稳定进入抓取阶段。


## GEN36 完整回归封版与全节点/上位机冷启动已完成

本节为上述“r2 运行中、尚未启动”的后续实际结果，不修改两次失败的原结论。完整 r2 在 258 个文件、1003 份来源上通过 7588/7588 项，0 失败/错误/跳过；原 256 文件的 7570 项逐文件计数全部保留，新增 18 项，源码运行前后不变，记录的网络/物理设备边界尝试为 0。C `verification/gen36_combined_r2/result.json` SHA `24f198c621304dfe97d33c8e94d829bda62ab03711996187bfeef1441b72b686`。最终独立审查 C `verification/gen36_independent_review_r1/review.json` SHA `10911503bdff858a62bfe9273c6cc9db2858957645eb4a9595d6ec6a4d91d208`，无封版阻断；旧 fixture 的 B1 由 441/441 单文件及此次完整结果解除。旧 r1 九失败和 focus r2 一失败仍原样保留。

源码封版 C `verification/gen36_release_manifest.json` SHA `04b8cdddb9cbe45d0ccdcb4fa9635dcf9f565aff8c616c0c22392d3e5ff4d0bf`，精确覆盖三份生产文件、两份既有测试的改动、两份新增测试及当前启动/验收辅助源。封版中的 installed 只表示当时本地源码通过验证，runtime_deployment_pending 仍保留封版时语义；后续实际部署由 D 的独立回执表达，不回写原封版。GEN35 历史基线仍按原 SHA 引用，没有将其旧证据递归改名为 GEN36 通过。

按用户先前“各节点和上位机你都要重新启动”及最新“继续处理”，D 实际完成一次全冷启动，simulation/core 两个新 systemd 用户服务派发均成功。核心 ROS 图 17 个注册节点全部属于新 core 服务组；11 个关键节点逐一核验 PID/start_ticks/父进程/实际入口，全部替换，GUI 有可见窗口，另包含 rosout、状态发布、手眼变换、感知、安全和数据日志节点。controller_loader_once 是正常退出的一次性加载进程，不把它写成缺失运行节点。冷启动验收 D `cold_restart_acceptance/result.json` SHA `0073c9fea51dbe7a34086c94d442290ae9b81ac2348eeefa71e3a9921adad5c5`，finalization SHA `cb6b0995b04cceb421acfa89c5b57384194ec9447d71119dcba77806765df678`。新 SDK enable epoch 下收集至少 20 个实测样本并核对末帧新鲜；这不追溯声明整个采样窗口逐关节稳定，也不证明真实电机运动。两控制器 running、URDF/手眼配对和 MuJoCo 就绪检查通过。

后续只读 D `post_restart_camera_idle_r1/result.json` SHA `7b625b62ebe0d80b81dec4a6afdaf3690b96ccbf2587c2039e8933910f9736d1`：RGB/depth 各四个递增源帧，最后两路同 stamp、年龄约 22 ms，图像 653×489，深度有限非零像素 145582/319317；GUI IsViewable，远端模型 loaded，SDK 末帧约 65 ms。任务 IDLE/inactive、手动、无活动 arm/hand action，control 仍 paused/revision41。保存的画面仅用于流就绪核对，没有作为启动抓取的现场清场、目标身份或路径许可。

GEN36 已在全新运行栈生效，一次补视上限为 1，选择仍是 unknown/observe_return；没有发起新的抓取、接近、闭爪或抬升。启动保留原正向使能，温度轮询 false/0、self-check 轮询 0；没有主动查询温度或发送失能命令。全部本轮日志直接在 SanStand，未上传 GitHub、未启用通用归档删除/上传。当前运行入口和进度已切到 D，C 保留为历史验证会话并指向 D。

仍待后续离线修复和验证：任务侧短暂 SDK 交付中断的有界等待恢复；fresh FK 横向偏移对应的完整开口包络；最小链的重复实物进入抓取。当前不能把模拟闭爪、冷启动或 U 去重写成这些问题已解决。反馈等待的源绑定设计与八类端到端场景见 D `pending_feedback_wait_design.json`，尚未实现。继续保持手动空闲和抓取暂停。


## GEN37 抓取启动前的实际开口交接检查：完整回归中

用户随后明确“已经对准了目标物，可以开始抓取任务”，并对新画面手部提示回复“已停止操作，双手及前臂已移开”（实际 question reply `call_24bdc116f6364ff2871af026453a30dc`）。原连续授权保留；此时控制文件仍为 paused/revision41，仅用于让旧 GEN36 运行代码保持手动空闲，待本次必要修复验证和新现场检查后再恢复。没有将更早或已过期画面作为新运动许可。本节 D 继续指上节实际 GEN36 冷启动会话，准备的新部署会话为 D `gen37_runtime/`。

旧版反例已经用精确 GEN36 的 1003 份来源隔离复现，见 D `verification/gen37_baseline_aperture_counterexample_r2/receipt.json`（SHA `2ca52089c1f2c6fa067a89ce4f9908da409b4b60005f3ef8c8252dd42223b328`）。真实候选生产后，40.5 mm 测试盒在显式 SDK/FK/TF 仿真接口注入正负 3.5 mm 侧偏，冻结包络侵入约 0.499/0.542 mm；原有限 X/Z 接触与支撑检查仍通过，四例均完成三段模拟接触运动和一次模拟闭爪。该反例证明旧代码的实际横向开口检查缺口，不能改写成历史实物实验的失败首因或实物夹持结果。最初 42 mm 输入不能生成候选，因此其失败记录不作为反例成立证据。

修复只涉及三份生产文件：`measured_contact.py`、`contact_execution.py` 和 `grasp_task_node.py`。在原有计划绑定的接近/闭爪提交处，使用新鲜 SDK 对应 FK 和实测开口核对原冻结 union 的夹爪中心线两侧可达性、有限 CAD 碰撞以及盒形模型原有预算；没有把整个 OBB 必须夹在无限平面间作为新条件，也没有给 union 再加一份模型余量。阶段 0/1 把已测残差投影到冻结终点，明确只是几何假设，不证明未来实测轨迹；阶段 2 用真正终点 FK，并对同一 SDK stamp/epoch/model/opening 重做原有限接触重叠和实际高度余量。新数值最多触发两次重新计算，只有新时间戳但数值相同不延长旧样本时效。原观察次数、阈值、控制权、源时间、目标变化及碰撞阻断不变，不扩展成连续跟踪误差包络。

专项记录均保持原始结论：首轮 task/gateway 的 317 项中 13 项失败，修复了真实 MRO 参数兼容问题，并仅补全三份旧路由/服务测试的显式边界替身和既有 kwargs 透明转发；原 test 名称、装饰器和断言 AST 保留。最终 D `verification/gen37_task_gateway_focus_r2/result.json` 355/355 通过（SHA `dee11a625722da8069975bf85751fcf5b772f1e62d982fc0c6c90dfa4dbe33cf`）。新增完整链首轮 12 项为 8 通过/4 失败：四负例实际已在预期阶段阻止动作，但断言只允许一种开口错误码；仅在新测试增加对真实模型 precision 拒绝原因和冻结模型 SHA 的严格断言后，D `verification/gen37_aperture_chain_focus_r2/result.json` 12/12 通过（SHA `9f19060f6b7a92f10c2c323723c3adc7b7dc52c1139c0b6d2b2d345f40922933`）。所有失败回执仍保留，未调整生产排序或阈值来迎合断言。通过结果记录的 Python 网络/设备边界尝试为零，仍以显式惰性 C SDK 仿真入口为前提，不声称 OS 级隔离。

完整组合正在 D `verification/gen37_combined_r1/` 运行，覆盖原 258 文件与两份新测试，共 260 文件、1005 份来源，预期 7638 项。实际结果、最终独立审查、封版、空闲计算节点/网关加载和新鲜画面验收尚待回执；当前 GEN37 只在磁盘源码，运行进程仍为 GEN36。只读 D `gen37_runtime/idle_during_verification_r1/result.json` 确认手动、任务和动作空闲、20 个 SDK 样本、epoch/selection 不变。尚未启动本轮实物抓取。任务侧短暂反馈被永久归为 TARGET_LOST 的有界等待恢复仍未实现，不混入本次开口修复，也不宣称最小链已经重复实物成功。

完整 r1 后续实际收尾为 7636 通过/2 失败，0 error/skip，源码前后不变、原逐文件计数保留、记录的边界尝试为零，回执 SHA `9ddca414b3b4a891a340991cc84d96a08876504a549d4e3bbdec5c84e3d6de4d`。两失败精确是 `test_gen26_direct_lifetime_downstream_independent.py` 中 `close-none-direct` 和 `close-none-observe_return`：该测试已用自定义 execute 隔离任务有效期，使用 `<robot/>` 与 `__new__`，没有 `_following_evidence_lock`；新真实闭爪检查正确拒绝了这份不完整几何输入。仅在该旧生命周期测试显式设置 aperture 边界替身并纠正文首范围描述，原预算/撤权/物理调用断言、参数化和用例数不变；生产代码和新增真实 SDK/FK 链测试没有修改。该模块 D `verification/gen37_lifetime_fixture_focus_r1/result.json` 47/47 通过，独立 AST 审计保存在 `verification/gen37_independent_review_r1/legacy_fixture_review_r2.json`。完整 r2 现正在 D `verification/gen37_combined_r2/` 以同样 260 文件/1005 来源重跑；通过前仍不封版、加载或启动抓取。最终相对 GEN36 预期为三份生产与四份旧测试改动，另两份新测试。


## GEN37 完整回归、加载与第一次实际补视抓取任务

完整 r2 后续实际通过 7638/7638，0 fail/error/skip，260 文件、1005 来源，原 258 文件逐项计数保留、源码前后不变、记录的 Python 网络/设备边界尝试为零。结果 SHA `8b2982a6de6bbadb3d58bb5477461ef4304089729f15bfd8e85a6fc86c2d7e9f`；独立最终审查 D `verification/gen37_independent_review_r1/review.json` SHA `83e03913e676a2d63629cf3ead6fd47a217090e95c7172fac29d74604705b208`，无阻断。封版 D `verification/gen37_release_manifest.json` SHA `1ef29fa3c200b139fb3b0fabaa3d6d34b12df76606047e24f61efcfaf6074487`，三生产/四旧测试及两新增测试均精确绑定；所有前轮失败原样保留。项目 `.runtime/gen37_baseline_source/` 已复制并读回核对全部1005源，基线 manifest SHA `08fd840510a03951b73b788dbe627bad43292b28d78da298f6bafa34b001b33a`，外盘回执 `verification/gen37_baseline_source_copy_r1/result.json`。

新运行会话 N=D `gen37_runtime/` 实际加载三个计算消费者和网关，四个进程更换，驱动、控制器、相机、路由和 GUI 等七个关键进程保持原身份。N `gen37_runtime_deployment.json` SHA `57c2ebbb55a567a37c842c51236319a8afca991619e41a327f657ca739fc44af`，加载期间手动空闲、epoch和selection不变，无轨迹/闭爪/温度查询/失能命令。N `current_progress.json` 与 `deployment_finalization.json` 是加载结束时 paused41 的不可变历史快照；之后的任务动态状态写 N `grasp_progress.json` 与 D `gen37_current_work.json`，不回写历史快照。

正式启动首帧 N `gen37_grasp_scene_r1/` 左侧出现拿物品的手，因此未用来提交运动。用户实际回复 `call_485dcbb075594ef2a6101c6034b20a0e`：“已停止操作，双手及前臂已移开”。随后新采 r2 精确RGB/深度、SDK与20样本readiness通过，实际图像未见双手/前臂、同一白绿盒可见。按已存在的持续授权和“已经对准了目标物，可以开始抓取任务”，控制从 paused41 原子恢复 active42，创建单次 observation receipt，并启动原录制包装器；没有重新要求一般抓取授权。

本轮实际记录 G=`grasp_records/20261017T032113.476278Z_a84cc89fc53e4c2b82680749d78b9b9f/`，selection 为 unknown/observe_return、generation2、stamp1792207276876482963，最多一次观察、不抬升。初始盒顶和四角/四边已 qualified；补视并非缺少两侧实测带。初始窄边38.650784 mm，经验U14.250109 mm加双侧fit总1 mm需53.900893 mm，超过50 mm，原2 mm reserve仍独立保留，U未重复计算。因此接纳 observation_prefix 计划 `fa4ab653f1f1d8746d2444af`。实际SDK关节从初始姿态变化到规划观察位，并完成到位稳定、新源数据与同目标确认；两参与者ACK及后续配准/融合见原消息与新审计。配准原记录的 RMSE约1.108 mm、平移约6.685 mm，融合union约60.109×45.008×21.220 mm。

任务最终**失败**，终端 `NEAR_FIELD_NO_REACHABLE_CANDIDATE`；没有进入接触接近、闭爪或抬升。G已封口 complete/recorder_closed，runner退出6；N `after_record_manual_restore_r1/result.json` 核对任务/动作空闲并收到GUI自有latched手动true。持续授权仍 active42，当前不自动重复启动。原离线链索引 D `verification/gen37_actual_attempt1_chain_index_r2/result.json` SHA `ec142e45111c7f8cfe778ccdaabd357a7b977871f72c88509a59232ff3d8a27a` 将首断分为 contact_plan / not_produced_recorded_rejection：新规划审计 selected=null，不是有效计划已送达后丢失；此分类本身不证明碰撞真实或gate正确。

进一步逐候选审计区分了终端名称：43个输入产生18个局部有效候选，稳定重检/变体后22条序列去重为16条，实际全检查，未因共享截止截断；16条端点IK hint均找到。14条在最终夹爪姿态的必要目标OBB碰撞预检拒绝，与出发关节位置无关；另2条在四阶段检查的 grasp 接近段发生指体/目标包络交叠，因此不能把本轮称为“IK无解”或证明整个物体必然抓不到。`MOVEIT_CHECK_ERROR` 在此是包装分类，须看内层 `CONTACT_SEQUENCE_PRECHECK_FAILED`。少量较晚 TARGET_LOST 消息的精确退役时序另审，不以最终错误名代替第一断点。

未完成调查：初始有效盒形在补视新帧因 `BOX_TOP_NOT_RECTANGULAR`（RGB边/角点臂不完整）未再次通过，程序使用窄的融合实测接触带。精确初始、到位及新规划三组RGB/depth/mask均已从封口bag按原stamp提取并核源SHA，见 D `verification/gen37_actual_attempt1_source_images_r1/`；没有用近邻帧冒充源图。纯离线几何审计 `verification/gen37_actual_collision_audit_r1/` 已复现14条必要碰撞与2条不定，并发现部分AABB交叠未在原有限STL网格上发现对应表面交叠；这仍不是整段路径无碰撞或运动许可。当前继续核对候选许可、有限CAD/包络、完整路径及盒形保留的规则是否一致。尚未修改或放宽生产碰撞条件，未新增角度或启动下一轮；GEN37软件通过不能改写为本轮实物成功。

## GEN37 补视位置、候选姿态和盒顶误拒的离线定位

用户询问14条终点碰撞与2条接近路径碰撞是否源于补视位置。D `verification/gen37_actual_collision_audit_r5/` 已核对原union、配准变换和14条必要碰撞；结果SHA `2fad695c74b3dec56b84603bf86a75eed641248841c4f4ccd5319aa78ac4ae15`。16条原候选均有端点IK hint。终点目标OBB检查不以出发关节位置为输入，不能据此判定补视起点不可达。原两条失败连续曲线没有完整保存在记录里，不能重规划一条新曲线冒充原曲线。union扩大与原2768点、注册变换吻合，未发现重复计数造成的数值膨胀。部分包络碰撞不对应已测点或有限STL表面穿透，仍不能将未见区域当成安全空间，不能套用producer原较宽接触许可放过执行检查。

候选姿态审计 D `verification/gen37_actual_candidate_pose_audit_r1/`，结果SHA `c3543d619d518ddb1f0205412914d4676ef756a3af2be44ffb6c58dc1bef0d59`：原生成器确实有沿窄轴53.698°、0°垂直下抓的两种腕姿。用原CAD、相同union、49.8 mm开口及原放置规则作纯几何检查，两者严格终点目标碰撞通过，最低桌面净空3.5 mm；这不是其IK或整段路径证明。该方向共同实测接触高度仅0.629657 mm，低于原2 mm要求，而且原runtime窄轴overlap probe没有有效有限样本，因此上游未接纳。最终幸存方向是40/45/50° yaw及5.85–14.54°倾斜；这些姿态产生于实测薄带筛选，materializer不读取当前起点。原1832点fused surface及完整证据没有独立存档，未复造近似表面冒充原件。首要问题更接近补视几何/接触证据与候选生成衔接，尚无证据支持单换出发位就能解决。

盒顶源帧审计 D `verification/gen37_box_source_replay_r1/` 已精确重现补视拒绝，seal SHA `4e7bf2dbee8b2298b4f42796769ebfe1022dcaf96e26d9b8fe8a2f04531400ab`。真实mask轮廓距完整Canny的四侧最大距离仅[1.414,1,1,1] px，右外边[364,343]是Canny像素而深度缺失。原算法把局部含条码侧面的非矩形mask统一投影为顶面矩形，少量上角像素拉出预测边，原裁后Canny距离6.8894 px；换完整Canny仍有3.6118 px，裁边不是唯一原因。底边两个Hough片段方向及offset均合格，各自长度18.688/18.162 mm低于原35%长度20.007 mm；保留两原offset并仅以共同跨度作proposal支持后，4个竞争解释仍全部因未观测mask外延3.422–4.866 mm拒绝。故碎片误拒是真问题，但单修分组不能声称盒模型合格、误差已解决或产生抓取方案。

独立区间审查 D `verification/gen37_interval_budget_review_r1/` 将“可保守包住投影占据空间”和“真实四个可接触侧面及其方向有证据”区分。不能只删mask外延门、取有利印刷线或缩小U。当前4种解释即使仅作跳过该早退的数值反事实，沿原标量共同族联合后需约59.948 mm开口（不含原独立2 mm reserve），仍超过50 mm；这是当前各向同性表示的结果，非所有正确表示的理论下限，也不是qualified模型。历史合格盒模型当前逐帧清除；直接缓存改stamp会违反source/support契约，且原初始U仍需完整保留，本次未实施历史模型大改。

任务时序 D `verification/gen37_actual_attempt1_chronology_r1/result.json` 另将source header和bag接收时间分开。接触候选拒绝先于任务FAILED；最早detector target_lost在任务终端后约12.465 ms入bag，producer-retired计划在后35.520 ms；看似提前364.743 ms的一条TARGET_LOST实际携带旧source stamp，记录收到在终端后130.009 ms。bag顺序不等于精确内部回调执行轨迹，但没有交付证据支持该旧header消息先导致本次接触规划失败。

以上均为离线定位，1005份GEN37源保持封版SHA，没有改生产/测试、放松碰撞、增加观察角度或再启抓取。新只读 N `idle_after_collision_source_audit_r1/` 确认无活动任务或arm/hand action、generation2、运行进程/源码仍GEN37；但GUI direct-mode参数此时为false，当前SDK姿态也已不同于失败补视位，不能沿用上次“手动true”的快照描述当前状态。N `current_scene_after_collision_audit_r1/` 新图左下有手部，保留作只读分析，不作运动提交凭据。原active42授权保持，后续任何执行仍需按当前现场、姿态及新鲜测量重新核对。实际抓取未成功，盒形与接触候选修复尚待完成，尚无新部署或完整回归可宣称。

## GEN38 当前盒体证据与交接修复：离线整链已通过，全量尚待重跑

用户再次“继续处理”后，磁盘代码开始 GEN38，运行进程仍为 GEN37，本节没有重新加载或派发运动。新分支以当前帧八角盒体的完整投影轮廓解释顶面和可见侧面，不再把所有 mask 像素投到顶面；来源 RGB/depth/mask、标定、目标身份和时间戳均保留绑定。原测量高度与其完整不确定域、seed/final 原始 Canny 响应并集、内部深度缺失、真实几何冲突、开口净空和路径检查均保留。各轴定位误差在同一模型中同时供开口与碰撞包络使用；推断面仍不标成实测面，不缓存旧模型改时间戳，也未增加观察角度或次数。

原失败记录的当前完整 source→qualifier 回放见 D `verification/gen38_recorded_box_contact_r2/`：完整轮廓区间建立，但顶面内部最大缺深度区域占 3.2490%，超过保留的 2% 条件；整体占据 80.3489% 已超过视觉分支 65% 下限，不是此次触发项。未生成 qualified 模型，未进入开口或路径许可。新版交接保留这一具体失败、占据和 interval 审计，旧顶面投影失败仅作为前次尝试，不能再覆盖第一未完成环节。独立 A 方案/有限关联搜索中的约 1.826 mm 几何冲突是另行组件诊断，不是该次真实 qualifier 的首个失败；有限搜索也未证明所有模型均不可行。原 union 点不能由序号追认为某一历史视角，因为旧记录没有逐点 view_sources。

整链新反例先暴露了原 16 KB contact evidence 上限：完整盒体证据已生成，但消费者以 oversized 拒绝全部候选。现采用严格有界的无损 zlib/base64 wire，旧小 JSON 逐字节兼容；新 wire 上限 64 KiB、解压上限 4 MiB，长度、SHA、canonical JSON、完整流和重复字段均核对，解包后仍走原来源、最终姿态、开口和碰撞验证，计划摘要仍签入实际 wire 全字节。真实近景 proof 的 codec-only capsule 从 69,161 B 到 27,758 B，读回完全相同；这份容器回执不是完整 contact 合格证明。

修复后的 D `verification/gen38_wire_chain_focus_r1/` 83/83 通过。独立 slab ray-cast 盒场景含真实可见侧面和缺失顶边深度，三种消息顺序及原延迟/乱序/重复注入均沿原生产者、注册、接纳和任务执行代码完成一次观察、三段接触与一次模拟闭爪，最终仍为 HOLDING/GRASP_HOLD_UNVERIFIED，无抬升或实物成功声明。原 GEN35 主链与既有门未被替换为成功桩；设备、SDK/FK、IK 和运动服务仍是明示仿真边界。

同时新增被动回溯：保存真正被检查的 retimed 失败曲线、控制器期望及首次碰撞样本；保存实际融合表面在当前帧和参考帧的完整坐标、view_sources 和身份，不重新猜测旧表面。按当前 lifecycle/审计 owner 归属回执，I/O 不持几何锁；存储失败只标 unavailable，不改原拒绝。late service reply 用冻结 request 与接收时间保留原文摘要和曲线引用，不覆盖新状态。专项 44/44 和 6 项大小边界检查通过；超过 16 MiB 不解析、单 compact 字段超过 32 KiB 省略的诊断限制明示保留。

完整 r1 在 269 文件/1018 来源上启动，独立审查随后以仅 44,785 B 的小重复响应复现：数值 validator 在来源集合核对之前进入 N×N 中间分配。为修复该真实反序列化边界，精确中断 pytest，保留 r1 的 812 项、0 failure/error/skip、整轮不通过与 interruption_reason；没有把部分运行记为全量通过。当前将 all-pairs 改为 256×256 分块精确归约，并在进入 joint 前核对像素唯一性和 producer 顺序，不采样、不减少任何 pair 约束，不调整物理门。专项等价检查、完整重跑及最终独立审查尚待封口。


## GEN38 全量封版与空闲加载完成，尚未发起新抓取

完整 r2 实际通过 7834/7834，0 failure/error/skip，270 文件/1019 来源，原 260 文件逐文件计数保留，原测试没有修改，新增196项。源码运行前后相同，Python网络/物理设备边界尝试为零，C SDK仍以显式惰性fixture为前提。r1中断的812项仍保留为不完整结果。原问题记录按当前最终shape SHA重放 r3 仍由内部缺深度孔洞3.249%拒绝，不能把该负例改写为可抓取。分块资源修复的82项等价验证与本轮最终整链用例均纳入证据；分块仅界定中间内存，CPU复杂度仍为O(N²)。

完整结果 D `verification/gen38_combined_r2/result.json` SHA `56461050d6d53ae6d4e68c605adab7aa1bec5857c47229f4c2c3a76c77bec347`；组合审阅 `verification/gen38_combined_review_r1/review.json` SHA `3d7fffbb0293bbdbdb38f59ce0eaa6a3151fe1eb4456825deea50817830bc571`；封版 `verification/gen38_release_manifest.json` SHA `3f1f510df0e46508b33fe4d1c5c0dcbecd64744dd745feb7798d9fe07b060b6c`。本地 `.runtime/gen38_baseline_source/` 已复制并逐份读回核验全部1019来源，回执 `verification/gen38_baseline_source_copy_r1/`。

N38=D `gen38_runtime/` 已完成三个计算消费者与网关的空闲加载，四个进程更换，驱动、硬件接口、MoveIt、相机、夹爪控制器、模式路由与GUI七进程身份保持。preflight 绑定当时新epoch/selection与active42控制原件，未使用旧部署姿态或paused41状态作当前依据；control字节不变，温度开关false/0，未查询温度或发送轨迹、闭爪、失能命令。加载前新图中同一白绿盒可见、未见手部，SDK姿态重新读取；这张图仅为加载前只读检查，正式运动须加载后重新采图与核对路径。

实际部署 N38 `gen38_runtime_deployment.json` SHA `92d6542fc7144c4e7f040558f12cb17b6ab53a314e74979f56655d61ff1c7429`；最终验收 `deployment_finalization.json` SHA `5fea6b794a20146b6641853aa13c92c68e6b071ed28a350b9f9eaec41f906a9e`。GEN37历史、source release和control原件未回写；GEN38 current_progress是部署时不可变快照，runtime_deployment_status另记pending=false，current指针在终态marker落盘后最后切换。实际任务动态进度仍写D `gen38_current_work.json`。当前手动空闲，新抓取/接近/闭爪/抬升尚未发起，不以模拟闭爪或软件全量通过冒充实物成功。

## GEN38 实际补视已完成：首断为当前盒形与注册历史几何冲突

上节为部署结束时的历史快照。随后按原持续授权 active42 和新采现场凭据实际启动一次任务。首次包装器 `grasp_records/20261017T051847.333908Z_b8b2dc13e86f4cd5be375ef911ad4b12/` 因调用参数误将现场观察凭据传作持续授权，构造阶段即报 `KeyError: scope`；尚未进入控制上下文或发送运动。该操作失误单独保存在 `startup_invocation_diagnostic.json`，录制包装器精确 SIGINT 封口为 interrupted，不称为一次实物抓取失败，也未放宽授权校验。

参数纠正后，实物记录 G=`grasp_records/20261017T052244.342291Z_3915b792075f456ba60886e96b5fab18/` 已封口为 failure，runner 退出6、recorder_closed=true。任务为 unknown/observe_return、selection generation3、最多一次观察、不抬升。观察计划 `f481839672600c7af013d471` 实际完成约26.5°补视；SDK关节发生真实变化、动作成功、到位稳定后两参与者完成三份同目标新源回执。最后新规划源为1792214632454550027，request28。终端为 `NEAR_FIELD_SURFACE_VIEW_REQUIRED`，此前没有产生接触计划，没有调用近景接触路径检查，没有接近、闭爪或抬升。

D `verification/gen38_actual_attempt1_chain_index_r1/` 已用闭合bag、原审计和新保存的CAS完整surface定位首个未交接环节：注册几何与当前源盒形未能产生 qualified 接触候选，并非有效计划被消费者丢失。终端之后才收到相关 TARGET_LOST，不能以其旧source header认定目标丢失导致本次失败。N38 `after_attempt1_manual_restore_r1/` 和 `idle_after_attempt1_r1/` 已确认手动true、任务和动作空闲、20份SDK反馈、11进程身份不变、1019来源仍与GEN38封版一致。持续授权仍active42，当前不会盲目重复运动。

本轮当前盒顶完整轮廓区间、unknown解释、87.268%占据及0.696%内部孔洞均通过；不能沿用上一实物记录3.249%孔洞的拒绝原因。真实首个盒形拒绝为 `BOX_MEASURED_GEOMETRY_CONFLICT`：2577点的raw+注册历史union中，点1226长向超出完整模型误差族4.546663 mm，超过原1 mm允许值。该点对应保存的snapshot surface点366、view_sources=[0]，追溯到初始测量源1792214567787272214。raw与surface精确去重、两个坐标帧及同一T的正反变换均已核对，未发现索引冒认或坐标混合。初始时序深度与mask、侵蚀及voxel重建可以精确产生该点，不可因最终原图该像素缺失就删掉历史测量。

D `verification/gen38_actual_attempt1_budget_review_r1/`、`gen38_actual_attempt1_identity_registration_review_r1/` 及 `gen38_actual_attempt1_registration_gates_review_r1/` 保留原数据与反事实界限：本次ICP平移范数5.960207 mm、最大点位移约6.26 mm、RMSE0.830047 mm；其修正使初始点在当前模型下产生上述冲突。固定本次T=identity的诊断也通过全部原注册门：707/869唯一对应、overlap81.3579%、RMSE0.699383 mm，而实际ICP为736/869、84.6951%。原包含未匹配罚项的NN总cost仍更偏好ICP；这说明仅用较小RMSE不能证明identity物理正确，也不能不经同源盒形、完整历史与路径检查直接提交identity。保存的历史已含此前注册视角，fixed-current-identity不等于全部原始视角都未校正。

即使只用最后raw作反事实诊断，完整窄向开口仍需50.532465 mm，另保留原2 mm reserve，超过50 mm物理上限；注册修复不等于此帧已可抓。连续已存帧新离线单帧估计中，有一帧的预算较小，但它不是历史已接纳结果，各帧名义refit存在波动，不能只挑有利旧帧执行。后续先核注册假设与同站位有界重采的事务边界，保留全部已接纳历史，不增加观察角度、不改原碰撞/开口/接触/新鲜性限制。本节仍为问题定位，尚无GEN39生产改动或新封版，实物抓取未成功。

## GEN39 注册选择与到位来源交接修复，完整回归待封口

在GEN38全部1019来源及其项目基线副本逐字核验后开始GEN39。纯注册新增固定rigid T的原规则验收，ICP优化和默认返回保持不变；新选择模块只比较原已接受ICP与其原identity起点。刚由同一原始snapshot/pixels、K/T和RAW几何合格的盒模型，只用于注册消歧：对每个T把**追加前完整已接纳历史**转到当前坐标，与raw作精确点并集，仍按原完整family及1 mm条件核对。原ICP一致则维持原选择；只有原ICP冲突而identity所有原注册条件及完整历史一致时才用identity。两个解释都不一致或raw模型不可用时，保留原ICP/实测候选路径；不按开口挑T、不删旧点、不把规则盒假设变成新的永久硬门。本轮没有实现泛化原位重采或增加观察角度。

原真实记录的initial1419与current869可精确重建，新离线双视图回放中实际ICP冲突、新策略选identity并重新产生绑定融合几何的盒模型。它不是缺失的历史三视图preappend原件，不能冒称完整重现该次实物状态；50.532465+2 mm开口仍被原门拒绝。另一个1656源即使单帧开口48.424 mm，对完整initial1419也仍有1点超出1.051206 mm，原门不通过，未被挑选用于执行。

审查发现必须补齐的前置入口：`observe_return_remote.py` 到位回执首次显式调用base注册，没有携带RAW snapshot/几何上下文。现保存当前准备真正拥有的RAW snapshot、原K/T及observation句柄，到位resolver返回同一raw owner；在commit锁外资格检查，phase advance前重核来源和生命周期，再将同一raw模型交给相同注册选择入口。资格期间或调用前已知source换代不再降格为“不可用→旧ICP回退”，而保留失效token拒绝旧提交。最终抓取模型仍对完整融合geometry重新qualify并绑定新geometry/model SHA，不能复用raw模型作计划。新增被动CAS同时保存完整preappend fused surface和原reference，避免voxel替换后无法恢复前态；只读回溯不授予运动权限。

分阶段验证原样保存：固定T接口191/191（44新增及147原测试），选择/原盒规则120/120，GEN38与新qualifier的11个真实schema1/2/3正负场景完整结果、模型及audit逐字一致；到位交接79/79；最终RAW owner/来源/原K/锁/前态CAS17/17。source handoff r2曾40通过/1失败，新resolver测试fixture缺少frames；只补真实SynchronizedRgbdBuffer后r3通过，未为断言改生产条件。注册r1另有1个新RMSE反例因夹带侧面实际可重新匹配而未越门，r2只修其平面fixture；失败原件保留。

独立整链前阶段8/8通过，扩展到位入口后最小2/2通过，最新其余6项待同完整组合统一执行。整链包括三种乱序、延迟/重复、自然原ICP控制、显式优化器候选provider的identity分支及拒绝反事实。候选provider只给固定6 mm T，真实验收器重算全部原注册门；它不是该合成场景真实ICP自然产出该T的证明。两入口都用真实原始像素/几何资格，仍经原计划接纳、任务冻结、三段接触及模拟闭爪，最终HOLDING/GRASP_HOLD_UNVERIFIED、无抬升，不称实物成功。

关键证据在D `verification/gen39_before_edit_r1/`、`gen39_registration_transform_focus_r2/`、`gen39_box_surface_focus_r1/`、`gen39_reached_box_focus_r1/`、`gen39_snapshot_handoff_focus_r3/`、`gen39_actual_source_selector_review_r1/`。完整组合、最终独立审查、封版和加载尚待封口；运行节点仍为GEN38，新修改仅在磁盘。没有因本轮编辑启动新运动，原active42授权保持。

补充作用域与耗时：真实reached resolver/fuser/preparation路径拥有rawcache，因此进入新增source/lifecycle复核；真无rawctx的旧外部调用仍兼容原单参measured分支，本轮不把这一兼容入口的全部既有竞态宣称已修。独立原数据三次注册相关全段耗时为3.014041/1.841450/1.864474秒，保留所有样本和VM负载，不当作最坏时限或实时新鲜度证明。针对冷启动开销，仅在确实向历史追加测量时做提前raw盒资格；direct及observe_return initial_contact的单帧seed不重复计算，最终融合盒资格及所有原期限不变。

当前已冻结5个原生产文件、1个新模块和5个新测试文件。D `verification/gen39_combined_r1/` 正式开始完整回归：275文件/1025来源，保留原270文件全部scope及逐文件计数，新增预期115项；实际完整结果以封口XML/JSON为准，不预填通过。GEN38运行进程没有加载磁盘GEN39修改。

## GEN39 完整 r1 暴露兼容回归，保留失败版本后修正

完整 r1 已封口：实际7943项、7900通过、43失败、0 error/skip，耗时1120.802秒；275文件/1025来源、源码前后相同、原270文件逐文件计数保留，外部边界尝试为零。结果SHA `a00bae4a4d141b88c86246b214779dc49d21ea7be5284a40c38651d7d6dcf8c7`。43个失败集中于11个旧有到位/迟到帧/注册交接模块：有效观测已产生，但无匹配RAW缓存时，新增helper将其一律视为旧来源，导致原实测注册路径提前返回。不能把这轮记为通过，也不能仅因新专项通过就部署。失败版1025份来源已逐字保存于项目 `.runtime/gen39_r1_source/`，manifest SHA `f370bc66429b3f2131a9a86a9db2db4c79793abf2674f5e927ca36a26ad08965`。

前文人工计数“44新增及147原测试”和“预期115新增”有误：实际XML为38新增注册测试及153原测试，共191；五个新文件实际新增109项，故完整r1为7834+109=7943。原XML、结果和测试不变，本段保留勘误，后续均以实际XML计数。

r2修正区分“helper进入时上下文不可用”与“处理期间来源被替换”：两种入口都捕获当前raw/latest owner和lifecycle，只有完全匹配的RAW来源才做盒资格；最初不可用则保留原实测分支，提交时发现捕获后的真实变化才拒绝。原callback还需在resolver前后和最终提交检查生命周期，并核对helper前的来源owner，防止旧回调在无RAW上下文时通过兼容路径影响新任务。移除提交检查前的paused写入，阶段切换仍由原advance负责。前文“调用前已知source换代一律失效”的描述已被这一区分替代；单靠helper入口的缓存状态不能证明旧测量被撤销。仅修改新增测试以准确覆盖这些语义，全部旧测试保持字节不变。完整r2、独立复审、封版和加载仍待完成；运行仍为GEN38，无新运动或实物成功。

r2专项：`gen39_reached_box_focus_r2/` 91/91通过（22新增、69原有），`gen39_snapshot_handoff_focus_r4/` 157项中156通过/1失败，其中其余7个旧失败模块131/131通过。唯一失败为新增generation-before测试断言错把目标身份变化当成同目标上下文不可用：该fixture尚未start_streaming，identity回退使用stream generation，generation递增已换目标，生产代码正确拒绝。只更正新断言，保留原失败XML及精确新测试原件；生产代码和560个原测试文件没有为此变更。`gen39_snapshot_handoff_focus_r5/` 26/26通过、source stable、guard0，结果SHA `91b62c40743e75456b9c2ef0df00f573ea940108f617a3e24a9650eeb011ac61`。因此原43失败已在对应11个原文件的200项专项中通过，仍不等同完整通过。独立availability/source review及identity addendum均保留，隔离状态探针不当作实际运动或全量测试。

完整r2已在275文件/1025来源上启动，预计7962项（实际以封口XML为准），源和测试冻结，最终审阅保持未完成。GEN39运行目录中的只读诊断新图显示SDK姿态已与原失败补视位不同；它不授予执行许可，旧路径不得复用。加载后仍需当前新图、SDK稳定性、目标和新路径复核。当前原active42授权未变，运行仍GEN38手动空闲，无新观察/接近/闭爪或实物成功声明。

## GEN39 完整 r2 已通过，实物验证尚未开始

完整r2实际7962/7962通过，0 failure/error/skip，耗时1223.755秒，275文件/1025来源；源前后不变、scope完整、原270文件逐文件计数保留，560个原测试文件未改，Python外部边界尝试为零。新增五文件共128项，分别34/26/38/22/8；与GEN38的7834项合计7962。结果SHA `fc79836715727c18c2dfd11d6da0421b49cca726fb8f42d2e7fd4c596fea13cb`，XML SHA `c8b604dad8e0e39f590beafcede5e9875b2470c2f1b745ab33a4b560363ccd1a`。完整r1的43失败及专项r4的新增断言错误保留原结论，不因本轮通过改写。

已验证到位ACK及随后新源两个入口同样取得RAW snapshot/K/T/geometry owner，原实测兼容路径仍可运行；处理过程中发生真实owner/lifecycle/identity变化仍拒绝，旧回调不再提前改paused。整链包含消息延迟/乱序/重复、自然ICP及显式候选provider控制、负例和原数据双视图重构，沿共同规划/接纳/执行达到模拟闭爪；这不是实物夹持成功或旧三视图状态的完整再现。候选1025来源已读回副本于项目 `.runtime/gen39_r2_source/`，manifest SHA `fc354396cc34f34b3be2434fa57e199019ff6c50c1b98afdf1c4854df804bea2`；该创建时pending快照不单独授权部署。

最新只读现场 `gen39_runtime/readonly_scene_before_full_completion_r1/` 采于1792219539697657108，白绿盒顶和可见侧面清晰，画面未见冲突手部，SDK姿态稳定于本轮新的观察姿态，manual=true/task inactive，generation3/原epoch不变。此图只作诊断，明确execution_clearance=false；最终复审、封版与空闲加载后仍需新的现场与SDK检查。原active42继续有效，此节尚未加载GEN39或发起新运动，实物仍未成功。

## GEN39 已加载，实际一次补视后因开口精度预留未产出接触候选

独立复审通过、无阻断，review SHA `5c225ea2ddb067907d2b3e4316765e19fc763605272f117fadab1a97f733ebdb`；release SHA `47a2f5148d585dfa0d938868453e8293fffdefc35290f1b788bc013703257030`。1025份封版来源项目副本 `.runtime/gen39_baseline_source/` 已读回核验，manifest SHA `b8507d205cdc6b8a25e42f22f7453e84f4ea7547b2f0482ef6c4705672dd9500`。首次preflight误给runtime输出目录，在任何ROS import前被verification路径约束拒绝；改用D `verification/gen39_deployment_preflight_r1/` 后通过，无源码修改。

通用compute loader首次关闭task节点时返回ConnectionRefusedError。旧task日志明确收到本次loader shutdown并正常退出，另两计算节点和八个保留进程仍在；响应丢失/客户端重连的具体传输细节没有记录，不当作已证原因。原失败 `compute_deployment_r1/` 保留。新增独立运维恢复入口只针对已钉住的旧PID/start_ticks：跳过已退出task，同endpoint验证和关闭其余旧节点，所有旧节点实际退出后才启动唯一新unit，接收两个reset ACK并核原八进程、选择、manifest/1025源/105项封版证据。独立审阅发现的MasterError/proc退出竞态、pin与endpoint问题修正后r4 helper SHA `e016504577fa9673cc7ab578ffce15ea83e049a339c2874cafdf4036f2c46a75`；未改封版源/测试。N39 `compute_deployment_r2/` 实际通过，gateway r1通过，最终四个计算/接纳节点更替、七个硬件/路由/GUI节点保留。部署 SHA `0ec603d044912fa929181804afc6ae7dab5b587c6cd682a3e1730cf89e7561c5`，finalization SHA `9148c3718161571ac51dd9f977bf6884ce4f21a7a1e97c6138c392ff516f8fae`，current指针最后发布GEN39。

新的 `grasp_scene_r1/` 与20份SDK、同epoch/当前姿态、generation3/任务动作空闲及全部来源核验通过后，按原active42授权启动，使用真正global authorization和原exact请求；历史移手回复明确只作历史引用，新现场许可来自这张新图，不声称收到新用户确认。录制G=`grasp_records/20261017T070447.445347Z_83343e1525b54994a6f491259995a100/` 已封口failure、runner6、recorder_closed=true。新selection generation4、unknown/observe_return、最多一次观察、不抬升。实际一次观察goal成功，到位SDK9样本无变化，双participant三源ACK后进入共同near worker。没有接触计划、没有接近或闭爪。

本次最终source1792220759499861717/audit9455bc56…的完整盒形v3已合格：占据约87.81%、内部孔洞0.184%、最大完整历史几何excess0.9028mm通过原1mm门；不是G38的4.5467mm冲突。窄向nominal36.99047+widthU11.13904+fit1=49.12951mm，只剩0.87049mm，低于现有独立precision reserve2mm，故tabletop materialized=0、`BOX_INFERENCE_PRECISION_VIEW_REQUIRED`，含reserve需51.12951mm超过50mm；12个learned候选也全部locally invalid，最终MoveIt checked=0。初始阶段另有46个CONTACT_SEQUENCE_PRECHECK_FAILED，为冻结目标OBB必要终点检查拒绝，不冒称完整连续接近路径已检查。初始日志法向±2.676768mm对before .5mm间隔的警告随后已有contact-height自动平移，不能以before间隔写成最终首拒。

实物首断目前定位于融合后未产生可执行抓取候选，尚未发现有效计划被消费者误拒或旧回调覆盖的证据。实际最终注册T=I本身不能证明新selector选用了identity；原choice/CAS与各入口来源仍在独立复核。2mm reserve的依据、各误差项及完整连续源预算也待核，不直接降低条件或挑有利旧帧重试。N39 `after_attempt1_manual_restore_r1/` 已收到GUI自身手动true回执，`idle_after_attempt1_r1/` 确认任务/arm/hand动作空闲、20SDK、11部署进程和1025来源精确相符。active42保留，实物未成功，当前代表原始记录完整保护。


## GEN40 完整误差包络与开口偏好修复，专项验证进行中

GEN39实际失败源完整2610点与原三帧已精确回放：模型本体、定位/yaw不确定域和每侧0.5 mm fit共需49.129508884 mm，另加固定软件reserve2 mm才超过50 mm。独立审查确认2 mm不是经标定的跟踪/定位误差上界。本轮将它统一改为producer、typed evidence和最终实测开口的偏好报告；完整模型误差与fit、真实SDK/FK、物理开口和有限CAD/接触/路径条件保持硬约束，不能将fit称为已证明的跟踪精度。

仅删除额外2 mm并不足够：旧拟合OBB的空白角点与完整family一起构成对称reach50.884430837 mm，原producer仍拒绝。新qualified-only planning enclosure要求模型绑定原完整geometry SHA、source frame identity注册及同support，对每个原测量点保留原1 mm几何一致性核对，然后包住完整family和全部原点的精确轴向极值。原点、顺序、来源和model source不变；未把约0.9028 mm长向实测外延裁掉，未缩小误差、挑单帧或仅保留有利点。通用fused geometry v2及其outward-only规则未变。producer验证所有原点，consumer沿既有可信producer/frozen-plan边界复核family及计划；当前wire没有所有原点，不能声称consumer独立完成all-points核验。

诊断CAS字段为空另有确切原因：原严格scene audit在box-enclosure改变planning OBB后才做metadata比对。现在只将同一严格audit冻结移到包络变更前，源、lifecycle与几何不一致仍返回空证据，不放松绑定。专项scene-audit实际9/9通过；实际源码AST仅改变调用顺序。另4项整链专项通过：三种延迟、乱序、重复消息路径沿原统一执行器至一次模拟闭爪；真实GEN39最终原数据重新生成6个producer候选，至少一条通过归一化、注册、typed ROS读回、计划hash、接触及有限CAD检查，在49.8 mm名义开口仿真中仍保留约0.670491 mm余量。IK、SDK/FK和运动边界是明示仿真，不代表原历史路径或实物抓取成功。

首轮开口专项102项有6失败，全部为新schema3测试将压缩wire外壳误作canonical JSON；旧61项通过。首轮包络专项85项有3失败：新负例fixture复制触发既有typed对象__getattr__递归，以及两项旧边界依赖原固定reserve。失败原源码、XML/结果和回执均保留，不记作通过。只修新fixture/codec及旧测试的真实物理不足边界；同一旧文件第3项原source-negative虽通过但因无precision request而覆盖退化，补明非空precision证据后仍检查原source误绑定。六个旧测试文件因政策契约更新而有修改，原case数量保留；不能沿用GEN39“所有旧测试字节不变”的说法。生产代码没有为专项断言改动，重新冻结后的专项r2与完整279文件回归尚待封口。

当前运行进程仍为GEN39、手动空闲，GEN40仅磁盘待验证。原持续授权active42不变，本节未派发新观察、接近或闭爪。新候选源码1029份已逐字读回备份于项目.runtime/gen40_r1_source/，manifest SHA fd8fab7a7fde24c98f17266a7de075758dfddfd868e8c10532bebc66ce72ee7b；其中regression_pending明确为true，不能作为已通过封版使用。


## GEN40 完整回归和独立核验已通过，正在空闲加载

完整r1实际8043/8043通过，0 failure/error/skip，279测试文件、1029来源，原275文件逐文件用例计数精确保留；源码前后相同，外部边界尝试为零。新增27/9/41/4共81项；六个旧测试文件保留原数量并按真实物理不足与完整P/F契约更新，其他269个旧测试文件逐字不变。r1专项失败与原源码仍按原结果保留，未重写为成功。完整result SHA `5e6b1bc0e9d01b5728826f7c482b3af79e18569ff61fa72b7f5eee62e935fc8a`，XML SHA `848e14bdc638f31fa83e7596c25eb63e53e70c5585d1b081bd10e98893785ddc`。

最终独立组合核验重新统计完整XML、来源SHA、项目候选副本、全部焦点/互审/运维证据，review SHA `dc0bfa8833571fc920d8693049f81b7c00e62259739283d2a15e484ef367abd1`、seal SHA `24f8283c3b74d043ca78cde2a712540322efb70597f72a310c04eee076e0fe4e`。5个运维helper均有静态独立审查；组合review脚本另经A独立复核，回执 `verification/gen40_combined_script_independent_review_r1/result.json` SHA `1a732210c9085ac3c701b26fccaeaafc6c140c88a1714c115b5b922d6d9760a7`，该互审不循环绑定进其自身脚本。所有证据仍明确IK/FK/闭爪为模拟，不证明实机路径或夹持。

封版 `verification/gen40_release_manifest.json` SHA `7d5e8042e8dc4c5735109b6e8d73dc0ab78436f720d51eed29f886f97a2f1c63`，86项不可变证据。项目 `.runtime/gen40_baseline_source/` 全1029份已复制并读回核验，manifest SHA `42b72a2b43401a559a4e230aeb8096b9fc939efe8334a68caefbc6ab233ef8f6`。加载前只读preflight在正确的verification目录通过，current generation4、20份SDK新反馈、manual/task/action空闲与原active42控制绑定；计算三进程和网关reload各已通过，最终整体验收尚以N40的deployment_finalization为准。驱动、相机、MoveIt、控制器、路由和GUI的保留身份按原部署链核对；不为日志路径重启硬件节点、不查询温度、不派发失能。正式运动仍需加载后新图、新SDK及当前路径检查。


## GEN40 已加载，实机首次通过接触路径预检，首断转到状态交接

GEN40整体验收完成：N40 `gen40_runtime_deployment.json` SHA `d2690f068204ba73f04f05dc41f8fa612a21371a8819c86eb4191de39e8ebc52`，`deployment_finalization.json` SHA `f6d33b1b192f1f99d44bcfab930780a7f5053537826eb77e2785c571d45371b4`。四个计算/网关进程更换，七个既有硬件/路由/GUI进程保持，current指针最后切换。加载后新图同一白绿盒可见、活动区未见手；20份SDK反馈稳定、与当次加载preflight关节差为0，原active42控制原件不变，随后按原持续授权启动一次真实observe_return任务，未改成direct或two_stage。

G=`grasp_records/20261017T081204.706609Z_3409a975a0884394ac089037ce9c767b/` 已封口为failure，runner6、recorder_closed=true。selection generation5；一次观察计划c4cf248d02617dfd5eab0330实际运动，到位10独立样本稳定后，两参与者回执同三源1792224795318095684/1792224795585365295/1792224795787299156。最终进入原near-field phase1。约08:14:22 UTC，同一候选4ead92839ee41310077bb905两次通过真实三段contact sequence预检；两次为候选选择/发布前重新检查，不是重复运动或闭爪。接近与闭爪尚未执行，这份路径预检成功不等于实物抓取。

request26在约69.6秒计算后、08:14:31完成accept阶段时被TARGET_PROCESSING_PENDING拦下，任务随后以 `NEAR_FIELD_DIRECT_TIMEOUT: no fresh near-field 6D preview after 90.0s; last=TARGET_PROCESSING_PENDING: waiting for measured station recovery` 结束。当前首个未交接环节在真实候选预检与发布/接纳之间，不能继续只按最后TARGET_LOST名称归因，也不能仅延长90秒或跳过新鲜测量。初始源本轮仍有BOX_MEASURED_GEOMETRY_CONFLICT，后续原measured fallback证据与盒模型资格仍须按本轮实际数据分别核对；不能把GEN39合格v3模型的原因直接套用为本轮已用到新包络。

已恢复GUI自身确认的手动true，readiness确认任务/actions空闲、1029源仍与GEN40封版相同、运行进程未变化；最新SDK姿态不等于原补视到位姿态，后续必须重新检查。新图仅作诊断，不是下一次运动提交凭据。操作状态回执 `verification/gen40_after_attempt1_operational_state_r1/result.json` SHA `1f2eed637913072155c37e60b187129eb5717482157b7de13eb6f8fb35378e94`；当前记录为未解决问题代表原数据，保留，不清理或上传。下一步核对producer纯clock期限、remote hard/soft quarantine与实际bag owner/接收时序；尚未修改GEN40代码、未发起第二次尝试。


### GEN40 已封口回溯：临时新帧缺口与纯时钟通知被同样永久清空

本轮完整链取证 `verification/gen40_actual_attempt1_pending_handoff_r1/result.json` SHA `d22f7d1cd42d132e827f642427854e7273ce50346c812dc3a2b70c3d681b3029`，seal SHA `2ba143a8210175df1bac619b46739c7b54c7fcd195eaf5991b87c332a0565a73`，25件原证据/索引，1029源及离线guard前后核验。两次accepted gateway预检之后，首个pending接收1792224865624195575，为新源1792224865330518007的station_accepted_feedback_bracket_pending_revalidation；SDK前后stamp1792224865305582708/1792224865585654750间隔280.072 ms，超过原200 ms限制。两端q相同不能证明中间无运动，此新帧必须保持未资格。9.45 ms后remote发布clock_only=false失效并清privatework；0.522秒后READY恢复。

第二类processing_deadline_pending从接收1792224868038490056开始，discarded_source=null，登记source1792224867152238130，geometry期限1792224867952238130，通知比期限晚86.25 ms而identity期限未过。producer idle_wait同一纯时钟事实在remote变hard清空；本机tick则已有clock_only=true保留private计算。真实AST内存回放证明两路不一致，见 `gen40_actual_attempt1_publication_review_r2/result.json` SHA `92ee51d836e7566bbfa311e6bcae3790ed2b4b3fbe7c6e08c066a50191c6ce80`；r1仅harness缺input_lock失败也保留。此回放是组件诊断，非端到端/实物成功。

request26最终取消接收1792224871429365873，距原任务截止仍14.641秒；有效接触计划没有发布或被task接纳，公共valid计划均只有原观察计划。未保留该次取消stack，因果描述受此限制，不能声称精确内部每个线程顺序。bag尾928份SDK仍精确补视位，整轮仅一次观察arm goal/command，无return、接近或闭爪。封口后近原位的姿态变化不在bag中，来源未知，不能写作任务自动回退。

下一版只研究分离未发布私有计算与新鲜执行权限：gap/缺回执时公开geometry invalid、禁止发布和运动，保留有界历史计算等待完整匹配的新数据；实际身份、pose/support、原输入矛盾或撤权仍永久撤销。状态、false object和空mask会乱序/重复到达，必须共享同一typed来源判断，不能只修status再被别的回调清空。当前仍为合同/内存原型阶段，GEN40生产未改，不改200 ms/90秒、不改source stamp。


### GEN40 真实几何血缘已闭合，当前不继续放宽视觉资格

源回放 `verification/gen40_actual_attempt1_source_replay_r1/result.json` SHA `5d6547ef7f8496ac0d5d9c0dbc34172927dc92f8745b6a9166f80434553fa45d`，seal SHA `45a16008b9c91efade5a23c8fff531ec55b44bda219b47024307a4e03213c584`，79件证据。实际947 raw点与2862点snapshot形成完整3662点，point digest与原CAS逐字节相同；2826 before→2862 after的ICP/T/indices/view_sources/stamps全部exact。实际注册保留非identity ICP，raw模型不可用，未触发规则盒消歧或GEN40 qualified P+F包络。v3原完整轮廓最大corner距离3.63474 px超过原sqrt(8)，原有一次bounded refit已执行；这与GEN39的49.129 mm+2 mm开口问题不同。

accepted4ead为原measured schema2候选及高度窗secondvariant，所需开口37.953206 mm。注册OBB经原pose/actualT复算误差6.66e-16；完整accepted ROS wire未保存也未发布，证据是代码+RPC receipt血缘，不能冒称原wire独立解码。日志6代表baseline-safe/visible计数，final六行audit缺，不能伪造候选行映射。3轮曾错误沿用yaml25补6洞的诊断已保留；实际不补洞由7461公开depthcount及完整point digest证明。当前已有实测候选通过真实路径预检，故先修状态交接，不改Canny/开口/碰撞门。


## GEN41 首次应用与专项回归：保留私有计算，执行仍须当前完整测量

本节是 2026-10-17 09:03:21 UTC 的阶段记录，替代上文“仅合同/内存原型”的当前进度，不改写GEN40实物失败。G40的真实首断已经区分：新帧SDK bracket缺口280.072 ms超过原200 ms，必须保持未资格；随后约0.522秒恢复的READY与之后纯idle geometry期限通知，不能一律销毁仍有合法来源的未发布计算。G40最终取消距原90秒截止仍14.641秒，接触候选虽已通过真实路径预检，却未交接至公共接触计划及Task；本轮未接近、闭爪或夹持成功。实际方案是原measured schema2、开口37.953206 mm，未使用qualified v3规则盒P+F/identity功能，不能把GEN39开口reserve问题套作本次首因。

GEN41将Remote与Task的status、false object、empty mask及公开geometry invalid统一到来源绑定的可用性分类。纯clock expiry才使用clock_only=true；真实反馈缺口仍为clock_only=false，公开geometry/preview保持invalid，发布及motion均被阻止。旧计算/来源仅作为私有、不可执行历史，在原身份/阶段/会话和单调期限内等待；完整本地typed pending证据或完整READY recovery因果证据可解释缺口。新READY仍须按原三topic、同owner/目标/父合同、当前SDK、support、完整geometry及期限准入，真正提交运动仍须当前状态和路径复核。真实身份、pose/support、原输入矛盾、撤权和到期仍hard撤销，原hard cutoff不回退。原200 ms反馈限制、90秒phase期限及原source stamp不变。

为避免false object或空mask先到时，Remote先发旧无因果clockfalse invalid导致Task永久cutoff，现有reason envelope只增互斥的station_pending_notice与station_pending_input。前者是完整已校验typed原status；后者只声明同父合同、较新source及真实片段SHA/descriptor、所有qualification/metric/motion authority均false。Task须核本地实际片段；marker只能有界隔离，不能解释反馈缺口、注册READY或授权执行，不能将一般legacy clockfalse都变soft。乱序与重复后的矛盾仍撤销。

早期r10/r11内存组件的旧hold设计已废：完整新READY自身已有逐源拒绝bracket与同owner/父合同的充分因果证明时，不再额外等过时的false object/empty mask三topic全到。新READY仍须自己的真实三topic和SDK原门；只含stamp声明而缺完整证据时才保持有界hold。历史r10零片段READY先到清private的反例、r11的54项组件结果和后续Task hardcutoff发现都保留；它们不代表当前合同或整条链已通过。

已对GEN40精确1029来源/8043项及项目副本、86项证据核验后，统一应用4个既有生产文件：station_compute_reacquisition.py、station_compute_wait_remote.py、station_compute_wait_task.py、station_contact_admission.py；新增3个测试文件，分别Remote62、Task37、跨节点链11项。旧279个scope测试文件逐字不变，未改旧fixture来迎合新条件。GEN41当前只在磁盘，运行仍GEN40，未在本轮加载或派发新观察/接近/闭爪。首次应用副本.runtime/gen41_r1_source保留失败版本，不能当最终已通过封版。

实际专项失败如实保留：Task r1共124项，16通过/108初始化error；跨节点链r1的11项全部失败，均因旧构造顺序先调用_clear_observe_return_attempt，新ledger尚未分配。独立静态互审未覆盖这个真实构造时序，不能以“静态无阻断”替代运行。r2只将该方法中两处新ledger.clear()改为空字典赋值，既支持首次初始化，后续清理仍丢弃旧义务；不改资格、SDK、cutoff或执行门。原源码/结果/XML及两行精确diff均保留。

当前已闭合的专项为Remote148/148（新增62+原60+26）和Task r2 124/124（新增37+原61+26），均0 failure/error/skip、source前后稳定、guard为空。跨节点11项r2正在独立运行，完整282文件/1032来源组合、最终独立核验、封版/加载和重复实物仍待完成，不预填未来通过。原持续授权active42保持；本节不重新查询现场或温度，不把模拟IK/FK/CAD/闭爪当实物成功。

回溯证据均在D=ros_log/full_latest_gen36_restart_20261017T012037Z/：verification/gen41_before_edit_r1/、gen41_apply_r1/、gen41_task_initialization_patch_r2/；Remote结果gen41_remote_private_wait_focus_r1/result.json SHA917b3e8d69f6ec170f0cd399350444ebd3c10b186d3aadf8b6f0dcb1ab1c29a6，Task r2结果gen41_task_availability_focus_r2/result.json SHAd854b86ab086ad7a382c26aeaa94ac9d61c146276bb22fa2540db0ef888df0b2；前版Task/链r1失败目录及gen41_task_candidate_independent_review_r2/保留。跨节点进度只查gen41_pending_handoff_chain_focus_r2/，其封口前不计通过。

新测试开发中的误判另留边界：首次None hook异常被普通Exception吞掉的表面pass无效，改为BaseException及四typed事件强断言后复现真实清private；早期恢复fixture只把双侧SDK给producer、未给Remote，导致后续TARGET_LOST/phase0属于fixture缺测，不归因原G40。只修新fixture向各原callback送真实双侧样本，并增加缺SDK负例，保留原失败和gen41_before_recovery_fixture_addendum_r1/说明。正确public relay-before_r2在双侧SDK齐全且原deadline保留时，仍真实复现旧版privatecert被清与TARGET_PROCESSING_PENDING，且公开invalid确实进入Task、0 contact/0 close。修复效果以随后完整真实方法回放和最终组合结果另追加。


## GEN41 完整 r1 暴露旧路由兼容，专项 r2 已消除原16失败；恢复间隙组合仍待修复

完整 r1 已封口，实际8153项中8137通过、16失败、0 error/skip，282文件/1032来源，耗时1447.178秒；源前后相同、原279文件计数保留、外部边界尝试为零。result SHA `65c45518e13a2104986afa967fe5b87ad33054a2ea48057660871c91ce55230d`。六个失败文件为原station_compute_wait_integration(2)、station_support_gap_consumers(4)、station_support_gap_three_owners(2)、station_contact_admission(2)、gen24_station_support_identity_wait(2)、gen24_support_gap_identity_independent(4)。失败版全1032来源保留于项目 `.runtime/gen41_r2_source/`，manifest SHA `d8af0c7a2205cea55115b7b0c295c54365accc485a37ba5dfa348caa09a56031`；失败XML和root分类回执保持，不记作通过。

根因是新Task availability router误接管已有合法类型：新帧processing overrun并非当前READY的纯时钟过期；旧support status先到后，false/empty不应额外建立无feedbackproof可解除的义务；历史来源应由原本地owner核验。只限定新router作用域，原parent/reference/support receipt/live cap/hard cutoff与fresh join保持；原279旧测试不改。新增8项普通overrun顺序/坏parent/原期限反例，原新增37用例字节前缀保留。

首次compat286实际285通过/1失败，result SHA `aa922b361378f009dac4021c9140652d735f2dff7e9d40eeda3a8e909d995935`；唯一剩余是已有support失败后的无新帧idle：header仍parent.source却携带discarded support源，不能视为纯clock。仅扩充该分类guard后，同scope286/286通过，0 error/skip，1032来源稳定/guard0，result SHA `e3eb7e00f73f2af02b6e9d951ddc70a32d3b08ca90ebd43d645f8e55469deb60`。286包括新增45、六失败旧文件154、原Task61和原late26；late26是完整279 scope以外的补充测试，不混入完整计数。当前Task为9ef5adf2，项目 `.runtime/gen41_r4_source/manifest.json` SHA `7aab091546768c7b49576c0800c64ec71cbf4ca68572f2273d46bf864ea3741a`。这不是最终full通过或部署。

部署前另发现真实可能的组合：SDK反馈gap尚未freshREADY恢复时，parent geometry先到期，原producer idle用parent.source发布processing_deadline_pending，同时保留discarded gap源及完整station_feedback_gap。原C11是在freshREADY之后才模拟idle，不能冒称覆盖此间隙。新C13仅在原11之外增加合法原producer echo整链和矛盾proof负例，正在当前生产源上做修前回放；原.522秒正向SDK数据、280.072ms拒绝跨度及原200ms/90秒保持，不改header/不把gap假称clock_only。合法组合须保留私有计算且公开仍invalid，矛盾必须即时hard；共享分类及后续完整回归尚未完成。`.runtime/gen41_idle_echo_before_source/` manifest SHA `65cb1523affdb0fa577cbcff78e0fe8ee9d72b6eda41faa5a261a9909fabf6b2` 保存当前修前源；不能把新增case设计当通过。

GEN41仍仅磁盘候选；运行进程仍GEN40。最新只读mid_regression_state确认manual=true/task inactive/actions inactive、selection generation5/observe_return、SDK新鲜，明确diagnostic_only、不是执行许可。本轮未新增实物动作，无夹持成功声明。当前全量失败与未解决组合的证据均留外盘，未上传/清理。旧e76和ea991最终检查脚本及旧prepared均保持原件；最终新源须重新完成整链和完整回归后才能封版、加载与现场抓取。


## GEN41 状态回执交接修复已通过两组专项，恢复完成整链与完整回归

修前完整13项回放 before_r3 实际12通过/1失败，已准确复现：生产者在反馈缺口未恢复期间发出携带原gap证据的idle通知，Remote/Task误当不可恢复变化而清除私有计算，随后原执行接纳报TARGET_LOST。result SHA 05500e08b332424f0db8f7de2644c4f3626e92d68653ff019195761da6a1706e。旧before_r1中两个新fixture错误与before_r2用户中断均保留，不作为该因果证明。

当前共享分类与两侧owner保存并核验原gap来源、父合同及完整证据；带gap的idle回执不再伪装成clock_only。恢复后迟到的原回执仅可作为一致的历史通知，不刷新当前测量或放宽期限。真实矛盾、目标/控制权/姿态变化仍撤销，公开geometry及运动资格在新READY和原SDK/目标/路径检查前仍无效。最终生产源四文件均已互审。Task兼容专项288/288及Remote专项150/150通过，源前后一致、零外部边界尝试；结果SHA分别afabd3c3ef8f9bc0d87e42f9d049ca3c53d2d76f3c397fc4561590717f969c28和8c2a36a5c093000a5f1cf222faca742445952e95e9e1551450da6e5d4bb79cb5。这两组运行捕获的C13不是其执行scope，后续仅该未执行整链测试文件改成C14，其余1031来源保持一致。

整链after_r4实际12通过/1失败：新READY已被接纳，迟到回执未撤销计算；但新增长时场景走到原执行检查时，计划年龄5.291秒超过旧GEN35测试fixture的5秒期限，正确触发PLAN_STALE，零接触/闭爪。这不应被改写为交接仍失败，也不应绕过新鲜度检查。生产配置原本为120秒，源码配置SHA0655edccd1de224d0b95249165e2bfde46c47ac36ac2d38110fd61ea608fc30f，只读ROS核对也为120，未修改生产期限。

仅新增整链fixture改为14项：长正例显式加载冻结生产120秒配置；同一长场景另保留5秒负例，要求原PLAN_STALE与零动作。原11项及坏proof反例不改，生产core不变。R6全1032源码副本manifest SHA d46f690d5188af5c639be8daab3c87d31cf43e95dc17769d3d6b7d43c5b9cde2。C14 r5在用户暂停时仅完成1项，returncode2/scope不完整，准确记作用户中断，不计完整通过或实验失败。

用户随后“继续处理”，按真实恢复回执将control45 paused改为46 active。SanStand已挂载、全1032来源读回一致；当前唯一C14完整重跑为verification/gen41_pending_handoff_chain_focus_r6。通过后方可继续完整282文件预计8168项（以实际封口XML为准）、独立最终核验、封版、空闲加载及新现场/SDK/路径检查。当前运行仍GEN40，GEN41尚未部署，本次恢复未启动实物运动，未证明夹持成功。


## GEN41 完整 r2 与封版已通过，正在原手动空闲状态加载

本节记录的是完整验证与磁盘封版已完成、空闲加载尚待最终回执的状态，替代前文“完整回归待完成”的当前进度，不改写GEN40实物失败。完整r2实际8168/8168通过，0 failure/error/skip，耗时1566.447秒，282测试文件、1032来源；scope完整、源码前后不变、Python外部边界尝试为零。相对GEN40，原279测试文件逐字不变且逐文件用例计数精确保留；新增三文件64/47/14共125项，与原8043项合计8168，没有修改旧测试来通过本轮。完整结果 `verification/gen41_combined_r2/result.json` SHA `42a97d0ae8d853ca049fa556fb13b378e8f33794d92e26020dc4ca66811869ac`，XML SHA `da0f341da60b5301f9721da003c304d7120cfe2abc875a6c9d7efc0fc07a5465`。完整r1的16失败、初始化108错误、旧SDK/optional字段fixture失败和用户中断记录均原样保留，未改写成通过。

最终C14整链专项r6实际14/14通过：5正例分别经显式模拟SDK/FK/IK/路径/执行器边界完成一次观察、三段接触运动和一次闭合，末态为HOLDING_UNVERIFIED，不证明物理夹持；9负例无接触/闭爪危险提交。长正例包含原producer反馈缺口期间的idle echo、完整fresh READY恢复，以及跨旧parent身份期限后原gap/echo重复迟到，当前来源和私有计算未被旧回调覆盖。当前READY仍须原SDK、几何、support、owner和路径门。结果 `verification/gen41_pending_handoff_chain_focus_r6/result.json` SHA `6d89f490407c3439f3cbbfa249cb3f7293b9aa9c62433a56662be599a123b15c`。长正例仅显式读取冻结生产YAML原120秒计划有效期并走原validator；同长场景另以原fixture5秒验证PLAN_STALE与零接触/闭爪，原after_r4年龄5.291秒的正确拒绝仍保留。没有改生产新鲜度条件、200 ms反馈门、90秒phase或原source stamp。

Task288与Remote150两组专项执行范围不含C文件，其捕获仍为旧C13；后续仅该未执行文件改为C14，其余1031来源精确相同。最终C14和完整r2则与R6全部1032来源一致，不能把A/B专项写成其全部捕获已等于最终C14。源码及旧279测试的精确绑定、所有专项/历史失败/XML/guard、项目副本和独立互审均经最终组合核验。

最终准备阶段还出现过一次运维输入schema错误：root额外传入的checker脚本互审回执使用reviewed_script_path/sha，而r4附加回执接口只接受reviewed_source_sha256，触发KeyError；这不是生产或回归失败。原失败 `verification/gen41_checker_r4_prepare_failure/` 与r4脚本保留。仅新增运维checker r5，分别严格验证源码映射及已知脚本互审类型、脚本SHA/R6manifest/全部7份当前源绑定，脚本互审不补生产coverage，未知类型仍拒绝；未改core或tests。r5准备与--final已真实通过，最终 `verification/gen41_combined_review_r5/review.json` SHA `cd079a6250a1a0cb27d7619ac61fd9e41948d463128eeaf2f95757870402f2e5`，seal SHA `15106982728f480054cc620e3887525fbaf4fa30ef8108d26685f7035706ec4e`。

GEN41 release `verification/gen41_release_manifest.json` SHA `b98c25da01b77582bff4567a791afed8b8c908fcfe391b3b84601276c9ed706d`。项目 `.runtime/gen41_baseline_source/` 全1032份已复制、读回核验，manifest SHA `61c2533a61070079fc58e18fade39eb4fa5ff673828ca1b3663d587b4c6994d2`。封版中installed只指精确磁盘源码通过离线验证，runtime_deployment_pending仍为true，不能据此称运行节点已完成GEN41部署。

root已完成原手动空闲加载preflight（manual=true、selection generation5、control46），正在执行compute加载流程；本节没有取得完整compute/gateway/finalization回执，因此只记“空闲加载进行中”，不记“已完成部署”。后续运行版本、保留硬件进程及current指针以单独最终部署回执为准，新的实物动作仍须新现场、当前SDK与原接纳/路径门。本次文档追加不访问ROS或硬件、不查询温度、不派发运动或失能，也不修改动态current_work。GEN40代表原始失败记录继续保护，本轮没有实物夹持成功声明。


## GEN41 已实际部署；一次补视后的首个硬失效发生于新数据替代旧 station pin

GEN41 原空闲加载最终已完成，前节“加载进行中”现由回执补齐：`gen41_runtime/gen41_runtime_deployment.json` SHA `4249d51b6044836c44359a8e9ac0b3d97c28afa204d2e8117e543c5058010409`。1032来源与封版 b98c25da…一致；完整8168通过仍是离线验证结论，不代表随后实物成功。

G41=`grasp_records/20261017T114614.348253Z_b91fa535543247a4808d10062586d34d/` 已封口为failure，runner6、recorder_closed=true；task cd6148ed87664d6bbcc7bf8bb587bd8b、selection generation6、unknown/observe_return，最多一次观察、不抬升。实际一次补视运动到位，SDK9份独立样本稳定，同三源1792237674179187774/1792237674387513637/1792237674650722503获producer与remote ACK，随后进入共同contact_replan。此轮没有有效接触计划或接触预检，没有接近、闭爪或实物夹持成功。

首个硬失效为Remote在1792237692650890827发布 `TARGET_LOST: station computation wait: station private pending: station_compute_wait_expired_or_future`。最后公开pending使用source1792237687588514328，身份截止1792237692588514328，硬失效晚62.376499 ms。Task最终 `station_task_owner_changed` 的状态header晚170.972347 ms，不能据此认定owner先行改变。用户随后明确说明失败后移动的是机械臂、诊断图处于移动中；该图不得反推成失败前目标/机械臂运动原因，也不是新任务现场凭据。

GEN42离线实际记录审查已封口：`verification/gen42_actual_handoff_review_r1/result.json` SHA `5b5c2d38a03b6815c59068368d98c9320d4aac63a70ee33dd0002bd14f57b146`，seal SHA `3ef432046a84a171b15d7d05b320f6e76228c146c0ea65c5201bf6e29d58b55c`，18件证据/索引、1032来源不变。硬失效前有46份带station合同的READY，全部有同source detected object和非空mask、归一化SHA与声明一致、station binding一致。最后4秒11套完整新三路；旧pin后的首个新三路source1792237687990439891于1792237688449651241在录制器齐全；最后source1792237692055045127于1792237692495166778齐全，比旧截止早93.347550 ms，在硬失效时自身几何仍剩204.154300 ms。因此生产者持续产出且录制连接持续收到新数据，首个未完成交接定位于“Remote新数据替代旧pin”。bag接收时间不证明Remote订阅callback已开始、取得锁或已接纳；历史缺逐callback/锁区记录，具体未推进原因仍待证实。

request40真正snapshot为1792237679451562404、三源1792237678248981237/1792237678533539533/1792237679451562404；12908.520936965942 ms后在tabletop候选生成后的ticket检查取消。早期SUBMISSION_REJECTED使用的7678533539533不能冒作最终request40 snapshot。已找回三份精确CAS（current/reference各1782点、preappend1721点），索引为上述审查目录 `request40_cas_inputs.json`；能够复建原注册输入。代码静态路径在普通新READY缓存/完整join之前验证旧reference；但不能仅由此或长worker耗时断言历史ICP一直占锁。下一步测量真实request40纯计算和共享锁持有区，并用原消息时序沿Remote→public geometry→Task回放，区分锁等待、结果未入缓存、消费者拒绝和后续覆盖。缩小共享锁范围的GEN42隔离候选尚未应用到生产源码、尚未测试或部署；当前不把该问题写成已修复，不加角度或放宽期限。

## 2026-10-17 用户要求全量重启已完成，当前任务等待新现场对准

在用户明确要求“重新启动各节点和上位机，继续处理没完成的任务”后，SanStand、相机和串口已识别，按原GEN41封版全量重启。运行记录N=`ros_log/full_latest_gen41_restart_20261018T011222Z/`（目录时间为UTC，用户日期为2026-10-17）。`startup_plan.json`、`startup_independent_review.json`、`startup.json`保存实际启动计划、独立审查与派发。首轮验收r1遇到 `/grasp_task_node` 尚未注册，deployment_passed=false，原记录保留；没有为此重写通过。r2重新验收已通过，关键11进程和完整17节点均来自新服务进程组，20份新SDK反馈、控制器running、上位机窗口存在、manual=true/task IDLE；不是只重启计算节点或保留旧硬件进程。r2 result SHA `ccada9df3f667986370bdbae6f4affe7dc241bbd84e5d169df2f9700b513c0a2`，`restart_finalization.json` SHA `287384047de03d1fc6375565de72dee60b61a298c986391396e683581d771db2`。

新图目前朝向地面、未见目标盒，已经请求重新对准，不能用于提交运动。持续控制文件保持paused47，此状态只在满足新现场/SDK/路径条件且准备新运动时由root恢复；继续查因和离线验证不受该硬件暂停状态妨碍。上位机保持手动，重启验收未发自动抓取或接近/闭爪。temperature monitoring=false、poll=0，未查询温度或派发关节失能。本次仅恢复原封版GEN41运行，不代表GEN42候选已加载；问题仍未解决、实物抓取仍未成功。新运行日志和审查证据均留SanStand，无GitHub上传或清理。


当前现场状态更新：用户已对问题call_f3676c24549c49af807bf02f0e28d871明确回复“已经重新对准目标”。N `diagnostic_scene_realigned_r1/user_realignment_and_visual_review.json`保留真实回复及同步新采SDK/画面审核；图中已见桌面白绿规则盒，无可见手或前臂，scene SHA `98b4042fbc1dd64f8c38b0566d103054dabc6888f1206798559f0aa535aa984c`。此前朝地面/待对准是重启后上一张图的历史状态，现已更新。此次用户回复没有声称hands_clear，记录也未伪造该确认；本图仍仅诊断、尚未启动运动，正式运动提交前须重新核对新鲜目标、SDK姿态及路径。GEN42离线查因继续，持续control仍paused47。


## GEN42 缩小共享锁与同代所有权恢复：专项通过，完整回归进行中

这是 GEN42 r6 的磁盘/离线检查点，替代前节“候选尚未测试”的当前进度；不改写 G41 实物失败。运行进程仍为原 GEN41，手动空闲、持续 control paused47。r6 生产 base SHA `fa011168dbf945f518934ffd6e0b0705d78a45285c8eabde5e5afafbcdc36818`、新增测试 SHA `9af9d9c0dab6fddd50c51f107aaa63e4a1e6ae77750f6dd39bee08ac9432edae` 已由 root 安装到磁盘并启动完整回归，尚未封版、加载或发起新抓取。

真实 request40 三帧和原 CAS 的离线受控对比已完成，N `verification/gen42_request40_candidate_compute_r2/result.json` SHA `5a4b0602eda79edd6258202e8696b1fd0a8586c66a06b079ffd6c90b02f3a7dc`。旧版与 r6 的 raw/fused geometry、注册、完整2549目标点、1721→1782历史表面、六个候选变换/审计和全部诊断逐字节相同；保留实际三源与 unknown-mode 不补孔策略。新测旧版最长 stream/geometry 外层持锁分别约411.729/411.712 ms，r6 约0.063/0.098 ms；耗时计算移到锁外，以原生命周期/来源/所有者比较后才提交。以上是当前主机含 tracing 开销的离线测量，没有重建 G41 历史 callback 时序；历史 bag 到录制器也仍不等于 Remote callback 已取得锁，不能把新测时长冒称原故障现场时长。

同代缓存竞争的修复不只防覆盖：geometry 或 box 的准备 owner 被新合法 owner 替代时，旧结果经 typed TARGET_PROCESSING_PENDING 返回局部恢复，不能拿 raw geometry 继续配合新 box 模型，也不能清空新 owner。原 main prepare 的两处取消路径先重核 ticket，实际撤权/epoch 改变等 hard 条件仍优先；旧 worker 释放原 private work 和一次性槽后，重新接收三份新源并 claim 新 ticket。新增真实 worker 反例在第二次 prepare 入口显式停止，只证明局部重采/重新接纳，不声称第二个计划或物理闭爪已完成。包含延迟、乱序、重复 topic 的正例另走原共同规划/接纳与模拟执行边界至一次闭合；这些模拟边界不等于实机 SDK/IK/路径或夹持成功。

额外补入的三个既有 fusion 测试此前虽在1032源图内，却不在 GEN41 原282文件执行范围，不能追称过去已被完整回归覆盖。首轮基线27项为16通过、11 setup errors、guard0；原因是 request_audit fixture 缺少 get_param_cached 的严格布尔叶参数 provider，报 GRASP_CONFIG_UNAVAILABLE，不是 guard 拦截了 RPC。仅该范围外 fixture 增加共同显式参数 provider，原四个测试函数、全部参数与断言 AST 原样，仍11 cases；原 SHA `6a9cdb93fe7152e0b03b79e477420fd9b0d83549621e51ca9a25cfe83049fe69`→`a3f05463fe04dfc3c2c75f29123261b65f758b68bd8468d15421c706696bcee3`。pipeline/recenter 原字节和断言未改；早期候选新增的四项 pipeline 回归由 r6 生产修复，不靠改旧断言通过。所有红结果保留。

隔离基线 r2 的27项测试虽绿，完整 result 因动态 exec_module 未注册 sys.modules 而缺 provenance 仍为 false，不当作验收通过；新 v3 从测试模块实际持有的 ModuleType 对象读取真实 __file__+SHA 后重跑，`gen41_supplemental_fused_baseline_r3` 实际27/27、result SHA `5fbd25861de80e2f7713df27992347dd24094f1ea307cb25bd87c667245ddd5e`。r6 `gen42_lock_after_all_r6` 实际82/82（新增21、原GEN32严格参数34、supplemental27），result SHA `804a18aee31f76b6e9038e92d01519036389436d4f24e5c400da945a2427b9ec`；两组源前后稳定、guard0、0 skip。source/fixture 和 helper 原失败版、修改原因与 AST 回执均在 N verification 保留。

当前唯一完整回归为 N `verification/gen42_combined_r1/`，runner SHA `226b7f0cb282be162ea3ccd5c6e236e4127a8e6b3d9f0769772169962e383342`。范围为原282文件8168项逐文件精确计数且全部原字节，另三份完整旧文件11+5+11及唯一新文件21，合计286文件/预计8216项、1034源（原1032+显式工具依赖+新测试）。失败 XML 仅可作为新增旧文件的 collection count 参考，绝不算通过；最终仍要求实际完整 XML 无失败/错误/跳过、guard0、来源前后一致及真实 base provenance。此刻尚无完整 result，不预填通过、封版或运行部署。sealer/三计算节点空闲加载 finalizer 只完成源码静态审查，不能用其草稿证明部署。

当前目标已由用户重新对准，上一张诊断图看见白绿盒；正式运动前仍须新鲜目标、SDK 与路径核验。后续顺序为完整回归封口、最终独立 review/封版、空闲加载三计算节点且保留其余八进程（含 gateway），然后才使用当前有效授权及新现场继续抓取；不增加补视角度、不放宽原真实碰撞/身份/新鲜度条件。本检查点只写文档，未接触 ROS/硬件、未发运动或查询温度，实物抓取仍未成功。


## GEN42 已封版与加载：实际补视计算交接完成，接触候选仍未产生

这是 2026-10-17 当地／10-18 UTC 的最新检查点，替代上节“完整回归中、尚未封版加载”的当前状态，原失败与阶段记录不改写。N 为 `ros_log/full_latest_gen41_restart_20261018T011222Z/`；以下路径均相对 N，实测 G42 为 `grasp_records/20261018T023244.888815Z_d5686c81c6144223b5adb93e60ca7cee/`。

完整 `verification/gen42_combined_r1/` 的真实 XML 为 8216 项、0 failure/error/skip，286 文件、1034 来源；原282文件字节及8168项逐文件计数精确保留，另含27项既有补充测试与21项新增测试。原始 result SHA `bcb025ac7b4826f165af21dfaa62f0b67b13feba25345340917a03186417ad18` 仍是 `passed=false`：唯一未过的元数据门是原282范围内未改测试显式导入的 GEN38 历史数值对照模块，不是测试失败。该测试与原备份相同，先核固定模块 SHA，再以独立名字只生成 expected 注册／融合结果；整文件38 cases，其中14+3+4共21项使用历史 oracle。全部383条实际模块路径与SHA已核，生产 canonical 模块仍来自当前工作区，其他外部模块仍拒绝。

精确 `verification/gen42_full_acceptance_addendum_r1/addendum.json` SHA `860eb6924eb29d22cd0440dfc757cc9961e6b4dc45617e2cedd610239ef1c7f2` 只接受这一个固定 label／路径／SHA，不改原 result，不生成伪造的归一化绿报告，也没有为元数据分类重跑8216项。最终独立 review SHA `50391db8ac0e26cd319b5b051a626a7db5ddaafa730e3a8e831a487842782dd5`，GEN42 release `verification/gen42_release_manifest.json` SHA `4ce3b5142b18e9968deff461d39a202f0fe6f91572394744abad67d29c4810dc`；原红结果、窄范围旧静态结论与最终完整结论分别保留。

实际 preflight 与 compute loader 通过，仅替换 task／remote／unknown 三个计算进程，保留八个进程（含 motion_gateway、驱动、硬件接口、MoveIt、相机、夹爪控制、router、GUI）。旧 sealed finalizer `dc6184…` 因 ACK 中整数 stamp_ns 与 XML-RPC selection 中十进制字符串直接比较而误拒，发生在 ROS 验收和 metadata 发布前；真实失败保存在 `gen42_runtime/finalizer_attempt_r1_failure.json`，旧 helper 与 release 不改。新增 r2 helper SHA `5f1068e87bffe048384a02c23cb37d6c36beb254694ee5384fd5aa9cdf5abedc` 仅改为原 `parse_selection` 的精确 canonical 比较；两个真实 ACK 均通过，stamp／generation／mode等12个变化负例仍拒绝，独立运营 override review SHA `2849bc7e3dd42bffae8d047d3903297d901c681eadfc88a3aa0dc9ba56d9b4a6`。r2 完成实际部署验收，`gen42_runtime/gen42_runtime_deployment.json` SHA `079d61b079bbbe1a837d4b9bf4b2ab7d82fdf953173f82653e1e4af4b4ef9d00`，明确3新计算进程＋8保留。部署时记录的 paused47 是历史快照，不替代此后动态控制状态。

G42 首轮已封口为 failure，策略仍为 unknown／observe_return，selection generation2、target epoch4／g1-t4，task_run_id `a3d1ec09c3be41658bece6fa0f9adb89`。一次观察实际运动与新鲜实测 CAD 终点检查通过；SDK 到位稳定、三源1792290821423293352／1792290821690501451／1792290821891707658完成同目标资格确认。随后 request18 使用新三源1792290822490436553／1792290822756854295／1792290823025146722，实际注册 `REGISTERED=true`，667内点、RMSE约0.663mm，融合初始／到位／当前三view共1707点。候选计算结果已到 Task；这轮不再是旧 station pin 等待到期、生产者没产出或计划结果未送达。

首个未完成环节是接触候选生成／局部硬检查：补视后规则盒推断仍 invalid，tabletop materialized=0；12条 learned 返回候选也没有一条通过全部局部检查，主因为 `BILATERAL_SURFACE_EVIDENCE_MISSING`，另有 stage profile 和 finger reach 拒绝。日志中的 baseline-safe=10／baseline-visible=10 是提案阶段计数，不是10条可执行抓取计划。Task 在1792290826.008220秒先报 `NEAR_FIELD_SURFACE_VIEW_REQUIRED`，没有接纳 contact plan，未进入接近或闭爪，不能把计算交接进展写成实物夹持成功。

初始视角14条 `MOVEIT_CHECK_ERROR` 已追到真实内因为 `CONTACT_SEQUENCE_PRECHECK_FAILED`，不是 MoveIt 服务异常。它们共用约37.432° jaw轴，完整目标包络沿该轴投影约66.611mm，超过49–50mm开口范围；需要区分候选朝向与完整包络的冲突，不能仅按名义窄边宽度放行。初始分类证据 `verification/gen42_actual_attempt1_initial_moveit_classification_r1/review.json` SHA `08b843d442e80885bfa48ea15054e1f0cfe4caa5fbe63a8ff441dcb3805234c3`。补视后为何已有轮廓仍未形成合格规则盒与候选，留给 GEN43 对原数据的离线拟合可行性调查；本检查点不把尚未封口的拟合尝试记为修复。

生产端 first loss 晚于首个 Task 失败约19.753ms：失败源1792290825956558704在825.986208秒开始处理，约34ms exact-TF等待后遇到 Task `FAILED`，原 callback 退役 station registration。该源 `frame_timing.arrival_station_invalidated_reason` 精确为 `station_compute_retirement_context_changed`，再转成通用 `station_frame_completion_qualification_failed`，first loss 为826.027973秒。错误发生在本帧像素分割之前，不是本帧新几何差的证据；phase inactive 更晚。私有对象指针没有逐回调 trace，不能伪造每个指针比较的实际值，但已记录的 FAILED 状态足以使退役检查拒绝。独立审查 `verification/gen42_actual_producer_completion_review_r1/analysis.json` SHA `bef70ba4cfc6b26af20d21c6a011e60e40892bc1efc8a5fb5355606c677c4337`，闭盘／无writer／完整bag SHA前后相同后仅提取文本状态，未读取图像做新算法回放。它是任务终态后的次生错误，本轮不为此继续叠加 producer 补丁。

失败后 `gen42_runtime/attempt1_manual_restoration.json` SHA `13b65ecae8100f3280d90209d038303e5dcfc3e7d63e6f097ea19ab88af8be4b` 记录 manual=true、task inactive、arm／hand actions inactive；未发送运动或失能。当时持续授权为 active48，来自实际“重启并继续”恢复；其后用户真实暂停以及本次恢复见下一节，不把 active48 当作现在的控制状态。GEN43原数据离线调查尚无新的生产源码、门限、模型或角度改动，也没有再次启动运动。后续真实硬件与现场必须重新取得新鲜凭据，不能重用本轮启动／部署／失败后的旧画面或SDK快照。1034来源、模型、helper与原manifest未因本次文档更新改变，日志与备份只留 SanStand，无上传或清理。


## GEN43 恢复离线调查：文档同步与暂停元数据澄清

上次用户暂停时，GEN42完整验证、部署与实测失败的正文已写入项目，但外盘镜像和问题索引尚未同步，收尾回执也尚未封口。本次先核对三份实际落盘内容，将项目已追加版本与仍较旧的镜像／索引分别备份并读回，再补齐镜像和索引；不重复追加已写入的GEN42正文。首次编辑前备份为 SanStand `maintenance/gen42_checkpoint_update_20261018T024138Z/`，本次恢复前备份为 `maintenance/gen42_checkpoint_resume_20261018T024740Z/`。操作文档不在GEN42的1034来源图或release evidence映射内，本次只更新文档，不修改封版来源、模型、helper、原始结果或manifest。

用户本次“继续处理”记录在 N `gen43_resume_r1/user_resume.json` SHA `27dacd766548d59ab0257b6fafb01377b7177a52e027b28c5ae6d67477a082cd`。root 的新只读运行核验 `gen43_resume_r1/runtime_state.json` SHA `fc9938cca5bccf826e3d5213f08e816d34d5bf9144814e334d143c0b3c0e6158` 确认 release仍为GEN42 `4ce3b514…`、1034份来源无差异、manual=true、task inactive，arm action状态为完成[3]、hand为空，无活动动作；unknown／observe_return selection generation2仍保留G42失败后的 `target_lost_requires_new_generation`。这些是恢复时的实际只读状态，不补成新鲜目标资格或启动许可。持续控制文件仍为 paused49，离线工作已恢复与硬件尚未放行分别记录；本次没有改控制权或发送运动。

原 `.runtime/latest_work_pause.json` 曾将GEN41的 running_release／b98封版／4249部署／8168项回归／G41失败和旧paused_ns，与GEN42的4ce封版／1034来源／8216项及G42失败混在同一对象中，还同时存在“工作恢复”与paused=true等矛盾字段。root已把原文保存为 N `gen43_resume_r1/previous_latest_work_pause.json`，从准确GEN42 checkpoint重建为 `running_release=GEN42`、`status=work_resumed_offline_analysis`，绑定本次恢复回执；文档维护没有改写该控制或进度元数据。`current_resumed_grasp_session.json` 内的 paused47 已明确标注为部署时快照，不取代权威控制文件的paused49；不可变release中的 deployed=false／runtime_deployment_pending=true同样是封版时状态，实际部署成功由独立 `gen42_runtime/gen42_runtime_deployment.json` 证明，不能据旧字段误报未部署。

GEN43目前只完成有限的原数据诊断，没有证明规则盒或整条抓取链已资格：`verification/gen43_existing_refit_candidates_r1/result.json` SHA `67b24e5c13a2abd758b5aebeb1b3b7437b34d504e4714ae52dcc5b39e457bac2` 只追踪原 `_refit_cuboid` 已保留的迭代候选，request1为18个、request18为7个，未改变原算法／门限，未得到同时通过原检查的候选。`verification/gen43_original_refit_step_probe_r1/result.json` SHA `df6afa7d19a0ebe85de38d39643b5c34e7925bd86d6bed35f6a4b105c186f087` 在原一步更新的33个比例采样中 `passing_fractions=[]`，`full_box_qualification_proven=false`。这些有限探针不等于所有可能拟合均不可行，也不是已经找到并部署修复；不据此新增角度、放宽硬门或启动抓取。

继续工作的入口是核对同源完整轮廓、盒形资格与完整开口包络能否同时满足原条件，并保留原失败记录作对照。GEN42已有的离线验证与实机计算交接事实保持，G42 failure／未接纳contact plan／未接近闭爪也保持。任何后续真实动作仍须重新采集现场、SDK、目标身份和路径证据；恢复时保存的旧画面或旧状态不作运动凭据。当前代表记录仍用于未解决问题定位，不清理、不上传。


## GEN43 顶面掩码语义修复：42项专项通过，实际工作区完整回归运行中

本检查点替代前节“GEN43仅做有限探针、尚无生产候选”的当前状态，不改写旧探针、G42实测failure或GEN42完整验证。N仍为 `ros_log/full_latest_gen41_restart_20261018T011222Z/`，以下验证路径相对N。

原request18的完整RGB外轮廓已通过原栅格检查（最大2.813543px，小于sqrt8），但旧cuboid分支把88%掩码覆盖要求施加在整盒投影，计11016/12527＝87.9381%，差8像素。相同模型的名义顶面投影覆盖10589/10894＝97.2003%。大量未入mask的侧面像素缺深度；这是几何射线解释，不能当成实测侧接触。原request1仍有完整RGB边／角支持不足，单此修复不会使初始视角自动合格；旧失败继续保留。

唯一生产改动为 `cuboid_rgb_interval.py` SHA `50e00a5b751ba0470f98c4215922bb6f05471784a364181c297ad5f617751d7f`。新显式policy在相同八角点模型上对名义顶面使用原88%掩码条件，整盒覆盖保留为诊断；producer、JSON和真实source检查共享区域构造、整数分子分母及比例。JSON重算投影分母，source再核实际mask交集。真正legacy仍需有限数值的整盒88%，未知policy／混合半套字段／伪造计数拒绝。完整整盒RGB、原栅格／定位／轴向与偏航误差、未知射线、外部延续／遮挡、实测顶面与全点一致性条件不变；缺侧面数据不补成深度或双侧实测接触。名义投影顶面条件与原实测平面top occupancy是不同检查。

原数据before/candidate回放先限定于原source资格、开口提案和完整包络，见 `verification/gen43_actual_box_handoff_before_r1/` 与 `gen43_actual_box_handoff_candidate_r1/`；独立review `gen43_actual_replay_r1_independent_review_r1/review.json` SHA `18a814788033d087d098ea457e7c264ae4cf5ebe9be0e6c6000581fc083fc9a5`。request1原失败不变，request18经原source资格函数通过，无跳门或替代模型；不把这份手构source-provenance snapshot写成三帧执行快照。

后续真实三源1792290822490436553／1792290822756854295／1792290823025146722经原fuser重建，before/candidate质量与原审计depth repeatability相同；历史融合像素未归档，因此不声称逐像素bit-exact。原注册reference/snapshot CAS恢复并精确比对，注册未重新拟合。全部2428实测点及完整误差族包络保留。原Remote生成6候选并归一化6条，原高度余量门拒5条；剩余1条经原+6.343992mm高度放置、apply_registration、最终registered geometry门、冻结contact消费者及三个计划位姿的aperture消费者通过。模型开口45.368625mm与最终实测union所需47.188206mm分别记录，历史49.8mm编码器开口余2.611794mm，原13.084140mm运行误差没有设零。必要终点重叠检查未拒绝，不等于完整contact-sequence服务、连续关节曲线、IK或全臂路径已通过。对照 `verification/gen43_actual_materialization_comparison_r6/comparison.json` SHA `9b3ea796aa4a019954bd6a8a2281f88919233167e240e5737ed0bc8f4b71e8fb`，独立review SHA `a76c1abb4e2fe3a0a33beaed0e0e9772ae043cd4bc8b099de0796c878a8b3c22`。

以上是历史参数内容下的离线计算：使用冻结startup YAML、归档grasp/multiview及原constructor默认，不声称掌握全部原live参数。R18参数读取在图像source前88.731ms完成，metadata录入bag晚108.564ms，关联依据是读取完成时间，不是接收时间；无逐图CameraInfo标定证明。几何与误差族仍是经验条件模型，不是未来三维误差的认证界，也不是本次新鲜执行权限。

最终新测试为supervisor37项（SHA `3b6722a0514f280aa7aaba28450a18a7e2dd8503359460c8b0e8d692abdb4cf6`）与modes5项（SHA `6b9d31328431558be8f9b79ca987febf9d33f2dde4381feb73be542d2cd0c4cb`）。独立slab射线、固定世界坐标mat和两面配色构造真实RGB／深度输入，原producer自己省去缺深度侧面mask；不替换mask、READY、身份、盒形资格或接纳门。三种消息乱序、迟到pending／旧preview、重复ACK／审计／start均只有一次观察、一次接触计划冻结、三段模拟接触动作及一次模拟闭爪，终态HOLDING_UNVERIFIED、无抬升。手动撤权和真实同源目标冲突两负例均无contact motion／close／freeze；设备、SDK、FK、IK／物理及transport提供者仍为显式模拟，不冒称原worker主线程或实物验证。

最终 `verification/gen43_joint_focus_r6/result.json` SHA `156f6e4c07e561a2364ed6f576f0b8d8495acf8e97353bafe812bef7926f9936` 为42/42、0failure/error/skip，187.829秒；1036来源前后稳定、模块实际导入候选、无外部边界访问或foreign，原286旧测试逐字未改。独立fixture／42项验收 `gen43_final_handoff_fixture_independent_review_r2/review.json` SHA `2dcbee73737e1558942de80aa168341019f18eb99e62620a231f930c72b0472a`。此前r4的40P2F、r5的41P1F及更早红结果不改写：负例时机和退休cache读取后来仅在新fixture中纠正。手动负例还明确定位原MRO先owner校验：manual唯一变化、目标源与selection／epoch／record均不变时，原context报owner_changed→原退休→原TARGET_LOST别名先返回，未到base MANUAL码。它是控制权撤销，不能解释成真实目标消失；本轮未修改生产错误码。

root已仅安装上述三文件，`verification/gen43_installation_r1/result.json` SHA `0dfcd2a1416718dc1b696d18a4461138141687265b4c0bf7e865ad10855a942c`；其余原1034图只允许这一生产差异。随后启动实际W的 `verification/gen43_combined_r1/`，288完整测试文件，原286文件／8216项逐文件精确保留，再加37+5，预计8258项；最终以真实XML／result封口为准。本检查点尚无完整result、发布manifest或GEN43实际部署，不能以42专项替代全回归。GEN42 rawfalse历史及精确oracle addendum保持，GEN43 runner只精确白名单同一历史对照label／路径／SHA，不忽略其他foreign。

共享validator还被motion_gateway缓存（ContactSequencePrecheckGateway→GripperGeometry→RegularBoxInference）。GEN43加载必须空闲重载task／remote／unknown／gateway四消费者、保留其余七进程；原父进程负责gateway respawn，禁止另起重复gateway。不能复用GEN42的3+8验收。新的loader与finalizer仅准备／静态审查，ACK用原canonical parse_selection，真实旧ACK正例和变化负例验证保留；它们不修改控制权或启动抓取。最新安装前核验确认原11进程manual idle，用户机械臂已相较旧失败姿态变化，后续须按新鲜实测重新规划。完整回归、封版、4+7加载及实物接近闭爪均另需实际证据。源码／模型／原结果不因本次文档维护改变；日志、备份、SHA回执只留SanStand，不上传、不清理代表数据、不查询温度。


## GEN43完整回归中断、历史模型哈希兼容与恢复边界（2026-10-18 UTC）

本节更新当前状态；上一节“完整回归运行中”和“原286旧测试未改”只描述当时r1的范围，不代表完整通过，也不预先证明后续兼容修改已验证。用户随后要求立即暂停，root向pytest发送SIGINT；`verification/gen43_combined_r1/result.json` SHA `255736d7c8c66a5161b3bf4eb5b8008752ee5eb4f011ee831a665e277114854c` 明确passed=false、returncode=2、scope_complete=false。XML已产出8056项结果，8055通过／1失败／0错误／0跳过；288文件计划8258项中的202项未完成。未执行部分不得算通过或跳过。原1036来源在该轮前后保持，外部边界访问和foreign检查未见新问题；这些不能覆盖未完成的测试。暂停回执 `gen43_immediate_pause_20261018T0401Z/pause_state.json` SHA `24c415e5c9d14b96d13b7b2d3049f899f69eb92898f21472ffe904c75b58225c` 保存中断与当次历史空闲观测，原r1日志／XML／结果保持。

唯一已见失败为 `src/alicia_grasp_modes/tests/test_gen40_clearance_enclosure_chain.py::test_exact_closed_final_source_traverses_new_enclosure_producer_and_consumers`，停在 `_actual_producer` 的固定 `_MODEL_SHA` 断言。原期望模型SHA `a52f80400af701553a7866f4791b6ff2913b70382e57ebb352bc37bea823e322`，当前模型为 `f0e3916e28ce6a0372c953f41ce0b82013c40dc49210f17af8c2d33f5219b336`。不能只换常量或忽略此断言就记为兼容通过，也不能把SHA变化等同于物理包络或误差改变。

独立同源计算 `verification/gen43_historical_model_hash_comparison_r1/result.json` SHA `9505bd2732141e897d512d77f355386a494769068dd7f12929769c063a61b6ca` 复用原历史source `1792220759499861717` 与原资格入口，对照保留的legacy cuboid函数；无ROS／硬件调用、未改生产或测试、未运行pytest。全部2610个实测点字节、几何SHA `7e64c0ded7835824b628c7a52f6b049adac0bba589dd96854bbe66162792bdb7`、原位置／轴／尺寸／不确定性／source及所有旧qualification字段逐值相等。差异只有新policy、整盒交集／分母、顶面交集／分母和顶面比例这6个显式coverage字段，以及由它们派生的model_sha256；按原字段投影后的canonical内容与legacy逐字相同，重新计算得到原 `a52f8040…`。新source／数值validator本身通过。该计算明确 `downstream_complete_closed_source_test_passed=false`：原测试尚未越过固定SHA断言，不能宣称其后候选、typed contact／aperture和wire链已过。

后续工作限定为给这一份旧GEN40测试增加显式兼容断言，同时保留旧字段canonical／原哈希与新coverage／新source检查，然后由新runner／sealer明确绑定修改范围，先执行46项专项，再重新完成288文件／8258项完整回归。本检查点两者尚待验证，不预填通过。旧42项专项及其模拟闭爪仍是原版本的历史通过证据，不替代新组合结果；数值物理门、生产改动范围及原实物failure均不改写。

用户本次“继续处理”保存在 `gen43_resume_r2/user_resume.json` SHA `526807637960df4de1f520afbf230fc6d2460b743c6cbeef673074a74ed5a7eb`，仅恢复修复与验证，**完整回归结束后先暂停，不安排GEN43加载、重启或抓取**。GEN43目前仍仅安装磁盘、未封版／未部署；运行GEN42与control paused49保持。`verification/gen43_before_source_install_idle_r1/result.json` SHA `dce63681ce6b0b72e77d7381c6d66ef3216667d5780c42763b4126922de085a5` 和暂停时manual／task inactive／无活动action只能证明各自历史窗口，文档没有新增当前现场观测。未修改运行指针、控制、生产源码或测试，未上传、清理代表数据、查询温度或发运动。文档原件备份和逐字节镜像回执保存在SanStand `maintenance/gen43_resume_r2_document_update_1792297969178023111/`。


## GEN43 完整 r2 通过、耗时分析与直接抓取授权（2026-10-18 UTC）

本节替代前节“46专项／完整回归待验证、回归后暂停”的当前状态，不改写旧失败。实际 W 完整 `verification/gen43_combined_r2/result.json` SHA `ac2a76cc400ffc644c02ad6175557fa905da94f54d72abbe413e838f5a50e299` 已封口为passed=true、returncode0：8258通过、0failure/error/skip，288测试文件、1036来源，原286文件的8216项逐文件计数精确保留，再加37＋5项。源码前后稳定、外部边界尝试为空，未读硬件或访问ROS；精确历史对照module沿原label／路径／SHA核验，不接受其他foreign。完整耗时2425.520578秒。先前 `verification/gen43_joint_focus_r7/result.json` SHA `4b569c2a1692a3df1e6bf06037682dcde22a9a0d53ff1aadb341b1afce5d0e13` 为46/46，含原GEN40完整4项、37项新合同、5项新原链正负例，261.773444秒。全部均为离线验证，模拟闭爪不是实物夹持。

唯一旧测试兼容修订为 `src/alicia_grasp_modes/tests/test_gen40_clearance_enclosure_chain.py`，旧SHA a2d73319cfc7bd5a0fba2ef53a3046c7cf2fd53dec0794c354bf6a4e7636edf1，新SHA e766140daef39331cfb6cfb797eabf6e6a477d2c0db228d71f9e99e626dd6084；其他285份旧测试逐字保留。当前生产模型与实际wire仍严格校验新SHA f0e3916e28ce6a0372c953f41ce0b82013c40dc49210f17af8c2d33f5219b336；仅对深拷贝移除那6个明确新增coverage字段及model_sha后，canonical摘要须严格恢复历史a52f80400af701553a7866f4791b6ff2913b70382e57ebb352bc37bea823e322。投影从不交给消费者，也未从生产摘要排除新policy。全部旧test断言、参数与4项计数保留；原2610点、开口、序列化、typed接触／aperture与必要碰撞断言均在46专项和完整r2实际执行通过。兼容证明 `verification/gen43_historical_model_hash_comparison_r1/result.json` SHA `9505bd2732141e897d512d77f355386a494769068dd7f12929769c063a61b6ca`，精确diff／备份回执 `verification/gen43_gen40_model_hash_fixture_revision_r1/result.json` SHA `14f5905f8035d7e97561d8cdd031d00ef5177a8be4237923523ac0f58bbcd770`。r1的用户中断8055P1F、42专项r4的40P2F／r5的41P1F、旧base MANUAL码预期错误及全部旧版本仍保留，不回填绿结果。

耗时并无证据表明主要卡在SanStand写入。完整JUnit各case计时合计2408.338秒；最慢10份测试文件占75.38%，前三份GEN41交接546.357秒、GEN39注册370.337秒、GEN42锁与原链268.996秒，合计占49.23%。本次新增42项合计126.281秒，仅占用例计时约5.24%。虚拟机实际可见12个逻辑CPU，pytest affinity为0–11、cgroup quota=-1；本轮仍是单进程串行测试，12线程不代表12个并发测试worker。收尾时进程累计CPU2444.15秒／经过2422.75秒，约占一个CPU核心100.88%。已有8秒采样约93.7%单核CPU、物理读0、写约0.60MB/s，支持主要成本来自串行几何计算和原链回放。8秒采样不是全程设备I/O画像，进程I/O计数也不是设备延迟曲线；不能据此声称全程没有磁盘等待。完整分项及采样边界见 `verification/gen43_full_runtime_analysis_r1/result.json` SHA `c3b12ee3e37c40fbdecbf9a283185488be63e459e9bb55087c9db449b3d0f8f5`、同目录cpu_configuration_snapshot.json，以及 `gen43_regression_runtime_observation_r1/result.json`。独立两worker并行运维草案尚未验证、未执行、未用于本次release，不能将其预期加速记成已测结果或改写本轮串行验收。

用户最新真实请求回执 `gen43_resume_r2/user_after_regression_grasp_request.json` SHA `702ef4e790999991a10695e437fb79075e886b0195fc34804f2f26f342bf6584` 明确覆盖回归后暂停：完成完整回归后，继续加载审定修复、检查新鲜现场／SDK／同目标／路径，再按既有授权开始录制抓取；不再等待重复一般授权。旧resume_r2仅离线／回归后暂停记录保持为历史授权窗口，最新行为以此新请求为准。本次文档维护不改变control、运行指针、ROS模式或任何执行权限。

截至本检查点，GEN43完整离线验证已完成，封存审查／空闲部署收尾中，尚未收到GEN43实际部署或新抓取结果。运行版本仍以GEN42实际部署回执079d61b0…为据。gateway缓存同一validator，后续加载须验证task／remote／unknown／gateway四新PID＋其余七原PID、原gateway父进程respawn、当前SDK、manual idle、selection／epoch与ready ACK，不能套用旧3＋8验收。真正运动前使用新鲜画面、测量和路径；旧G42 failure保持，无接近闭爪或实物成功结论。部署及实测结果取得后再另补实际回执，本节不预填未来成功。

文档维护已先备份项目正文、外盘镜像和问题索引，逐字节读回核验后才写入；本次回执位于 `maintenance/gen43_full_r2_document_checkpoint_1792301063197551196/`。日志、备份、原失败与代表数据留SanStand，不上传、不清理、不读取温度、不发运动或失能命令。


## GEN43 实际部署、最小交接完成与预抓取开口失败（2026-10-18 UTC）

上节“GEN43尚未部署／四消费者加载中”为历史检查点，现由实际回执替代。`verification/gen43_release_manifest.json` SHA `108ce46746e0331453a03639dbfdbb23000e7ba2d3ff11f393074f06dba4dd15` 已封版；`gen43_runtime/gen43_runtime_deployment.json` SHA `c07d0753ef3840cb5a578dcae2be793550b62c5be79ec77f2924ade565e2c464` 与 `deployment_finalization.json` SHA `377f9b71daabb99a7cd195f5cefad49709ff889f5517c459140d2a5497b0f442` 均通过。task、remote、unknown perception和motion gateway四个消费者换新PID，其余七进程保留，硬件／相机／GUI没有因本次计算层加载重启。加载时paused49、manual idle只是该时点快照；新鲜图像审阅与20SDK稳定检查后，本轮以active50启动，见 `gen43_runtime/user_grasp_resume_control.json`。没有新造用户hands-clear确认，现场依据是原授权与本次精确新画面检查。

实测记录 `grasp_records/20261018T052442.803648Z_891dd95b290a47f8a5ee478e99e37329/` 已正常封口failure，bag SHA `a33310e55a8d19cb4e37f864a11a0b7eae8b4c28ad9498b4055dc683994369ae`。初始request1的33条严格候选均未进入执行，随后选出已检查可达的一次补视计划 `1aaaf56afe67999ac70de9d9`。观察运动完成，SDK9个独立样本稳定，双方requalifying ACK均确认同一三源 `[1792301137420543193,1792301137619771718,1792301137764233589]`。到位后request17使用后续三新源 `[1792301138087765216,1792301138286787748,1792301138488024473]`，生成并交给Task的接触计划为 `5c6b13b03534529f4ea083be`；same-target measured registration与support continuity已确认。首个候选的 `13-end/left_finger` OBB碰撞被原有限接触高度局部修正解决，后续严格预检通过并接纳，不把这一中间拒绝当最终原因。1792301180.343秒双参与者prepare／retire完成后，进入原执行器并实际到达近场预抓取。

本次首个没有完成的交接已推进到“近场预抓取的真实到位测量→后续接近”。1792301303.477799秒原 `_validate_measured_aperture(plan,gcfg,0,'reached contact pregrasp')` 拒绝，1792301303.497311秒Task FAILED，StartGrasp返回false／runner6。所选contact evidence为 `fused_measured_bilateral_surface`，inferred_model=null、inferred_required=0，本轮该计划并未使用推断盒模型；固定union和fit均未改变，不存在本检查临时增加推断不确定度。实测夹爪开口仍49.800mm，与规划及补视时一致。

封口bag的原签名计划与原pure evaluator已严格复现运行数值至1e-12。名义居中jaw-line区间为±20.433196mm，计入每侧0.5mm fit需41.866391mm，49.8mm余7.933609mm。真实预抓取残差投影到同一固定contact后，区间变为[-15.083032,+25.812893]mm，单侧含fit需15.583032和26.312893mm；对称开口因此需52.625787mm，欠2.825787mm。区间总宽仅从40.866391变为40.895925mm，主差异是其中心相对jaw线偏5.364931mm，而本开口在该宽度下允许偏心约3.952037mm；正侧超出半开口1.412893mm。诊断反事实只保留平移残差时仍失败、仅保留旋转时可过；这不是可相加的误差分解，也不授权新运动。证据 `verification/gen43_actual_aperture_failure_r1/result.json` SHA `c3a412487a2460dad9fa6235269961d25668246fb9278ae18a4ca439d75bca72`，原plan wire、真实反馈窗口、运行report和四种纯几何比较均保留。

原补偿服务 `/supervisor/compensate_pregrasp` 已真实执行一次held-axes feedforward，Joint2／Joint5保持；命令增量 `[6,0,4,-4,0,32]` count，实测响应 `[7,0,4,-4,0,31]` count且方向／超调／未命令轴检查通过。位置残差由11.122040mm降至9.987628mm、方向约4.49度，原pose0通用10mm／5度收敛合同因此返回 `PREGRASP_MEASURED_CONVERGED`；后续独立SDK到位检查为9.987494mm／4.529985度。这里“通用到位合格”不保证对称开口仍覆盖偏心目标，后置aperture正确阻止后续接近。原6mm精度偏好不是硬门，不能把这次终止写成根本未做纠偏。

该单次episode已在提交前标记consumed，Joint6命令用满原每轴32count预算；原gateway对同一epoch／plan重复服务返回 `PREGRASP_EPISODE_ALREADY_CONSUMED`，不能简单再调一次补偿或绕过开口检查。最小后续工作是对原有限纠偏的目标／停止条件加入同一固定计划的aperture几何适配，并用本次原失败重放验证，保留全部开口、真实反馈、路径、控制权和原episode预算；当前尚未实现，也未证明现有预算内必有可行修正。停止条件与源码证据见 `compensation_stop_analysis.json` SHA `860c91b1543b00ff23c87c556f648137cacb67150a9789b055c8c01de574114d`。

运动中出现的remote `OBSERVE_RETURN_TARGET_CHANGED: previous visual evidence retired` 与近景support coverage不可用不作为终态原因；Task明确保存冻结执行权限并完成预抓取，到位后才由实测开口门拒绝。没有据此声称发生真实目标几何变化。失败后 `gen43_runtime/after_attempt_manual_r1/result.json` SHA `e24af734977a734dbaa994f52f258acf749559fc2673b605a1b1cc340562e32c` 确认GUI手动回执、generation3、task／actions inactive；本轮没有接近／闭爪／抬升成功证据，实物抓取仍未成功。当前代表录制继续保护，生产／旧测试／门限未因本次定位修改。


## GEN43 双进程有限试跑、用户视频与资源使用约定（2026-10-18 UTC）

本节更新前文“两worker草案尚未验证”的当前状态，不改写本次release的串行验收或实物结果。独立运维helper `.runtime/verify_gen43_two_process_draft_20261018.py` SHA `82c6efbf6947577c561ea7427d4dd8fd346b16f1a7ee0f5302d384751564be3b` 经过只读评审（`verification/gen43_two_process_draft_independent_review_r2/review.json` SHA `dc002b2df70c30b9b5d3dd1b5b21574cccdf2aff64f8d2b453cfa9e29674f613`）后，仅运行固定5个完整测试文件的pilot：两个GEN43新文件、GEN35最小链、GEN38 cuboid链和remote streaming。两worker分别50／446项，汇总496P／0F0E0skip，精确用例身份与历史同批一致，无遗漏／重复；独立临时目录、ROS日志目录、边界守卫和模块来源记录通过，1036份来源前后稳定、guard0，无残留进程组。实际 `verification/gen43_two_process_pilot_r1/result.json` SHA `5abbca04b05a8f0704d84c6e79943fd77484d2b49c0a571c20ceb5a9ba5edb67`，墙时114.901048秒。

同批496项在较早串行完整r2中的case计时合计268.620秒，与后续并行pilot墙时比较约2.34倍、表观缩短57.23%。这是非同步A/B，前者是分段case计时合计，后者包含启动及汇总，负载、执行顺序和单文件耗时也有变化；不将全部差异归因于并行，不承诺8258项完整范围同样加速。两worker累计CPU为218.698610秒，整轮平均约1.903核；32.153秒采样窗口约2.005核，确认真正使用两个核心。该短窗口系统iowait约0.104%，不能代表全程I/O画像。只读独立核验与原采样保存在 `verification/gen43_two_process_pilot_monitor_r1/verification.json` SHA `e8361d8a905351de2be64cd259008c3bc97193f4a0ec1cb16bf26306ceb3066b`。有限pilot不是新的完整回归，`full_regression_passed=false`，helper不属于当前release；当前唯一8258项完整验收仍为串行 `gen43_combined_r2/result.json`（ac2a76cc…）。尚未执行parallel full，不能用496项替代288文件／8258项封版证据。

用户明确要求以后“充分利用好所有的资源，提高效率进行优化”。IDE根 `/home/zhuyupei/alicia_wa_full/AGENTS.md` 已追加“回归与资源使用约定”（本检查点SHA `c9f1b386fac429d6acf7090e19b193daa10fae753f0a2125ced2ab80f1e920ba`），该文件不在封存1036来源图内。后续先核实可用CPU／内存／负载，以历史耗时均衡完整文件分组；各worker保持独立日志、临时目录、隔离和来源，精确合并用例。在线相机、规划和机械臂实时控制优先保留资源，按实际负载决定离线并发；不把占满全部核心作为目标，也不无故重复源码未变的已通过检查。完整范围与更高并发仍须实际验证，不能由本次pilot推定；SanStand主存储及硬件约定不因提速改变。

用户本轮原话已保存在视频review：“上传的视频是这次抓取任务一次补充视角后运行的路径，可以看到还是很准确的，就差最后的下降闭合夹爪了，以后一定要充分利用好所有的资源，提高效率进行优化”。原视频 `/home/zhuyupei/Videos/092bd34b84d40c8bb9b159dccd26ef52.mp4` SHA `1dbcec956c93edf748df393da431472e9b51f662c01d0443e48755231ae35436` 未改动；SanStand `verification/gen43_user_video_review_r1/` 保存0／25／60／95／115／129.5秒六份采样、原路径／SHA清单与审阅。manifest SHA `022703a06e4535d4b49e13585c7095f33e8816981a7e522544279f93bec52065`，visual_review SHA `43a879ba1edf99a269c4ed2b234d158e5199b62ce94a00c83d13f598225d4fbb`。采样支持张开夹爪向静止盒子运动、转向并停在上方的记录；未见最终下降接触或闭爪。外部斜视视频不能测定毫米级居中误差、证明实物夹持或作为当前运动权限。

本轮实际链已到预抓取，随后49.8mm实测开口无法覆盖52.625787mm而停止，前节签名计划／SDK／几何复现和手动空闲回执保持。视频所见“接近正确位置”不取代原aperture门，也不证明最后下降闭爪可以安全执行。当前仅继续原有限纠偏预算内的几何适配分析，尚无新生产修复、完整验证或新抓取成功；不修改开口、路径、反馈、控制权或episode预算。

本次仅维护操作文档、同名外盘镜像与问题索引，先在 `maintenance/gen43_efficiency_video_document_update_1792301813536294342/` 备份并读回核验，保留前节完整实物结果及全部历史红／中断结论。用户视频原件、六份外盘采样、资源要求与有限性能证据按原路径／SHA可回溯；不上传GitHub，不清理代表资料，不修改生产／测试／运行控制或封版来源。


## GEN43 八worker有限试跑与资源利用后续（2026-10-18 UTC）

用户随后追问12逻辑核为何只用两个。两worker是先验证隔离、来源、完整用例汇总及退出回收的有限试跑，不作为可用资源的上限。新运维helper `.runtime/verify_gen43_parallel_offline_20261018.py` SHA `b77bbb8d937a47b250dda70e6a272a91e9cdd10f097a12c1c406294792f22af0` 支持显式worker数和auto，按实际affinity／cgroup CPU配额、当前MemAvailable及保留预算选择并发，当前上限8、为相机／规划／实时控制预留4核。每片保持原OPENBLAS／OMP为1、完整文件历史LPT分组、独立临时／日志／guard／来源记录；相关新合同分片须实际加载改动模块，每个导入均严格核验，汇总还要求全局实际加载，不凭两个新文件强迫所有分片各持一份。已验证旧helper82c6…和旧两worker结果没有改写。

默认内存预算为每worker768MiB加2GiB系统保留；当次可用内存略低8GiB时，auto正确选择7，不把8虚报为资源充足。本轮经review显式使用8worker、每worker704MiB，仍约为先前观测315MiB峰值的2.23倍，并保留2GiB和4核；执行前重新读取预算且通过。该数值是可说明的试跑预算，不是完整回归的峰值保证。实际 `verification/gen43_parallel_eight_pilot_r1/result.json` SHA `76cb6060cb8ce6550af0f48b118310c1f230a84da1af5ed3d257cc748e73fdac`：20个完整文件、1414P／0F0E0skip，8片分别5／26／4／46／274／170／149／740项，墙时124.443628秒。精确用例身份、旧历史同批与合并XML无重漏，1036份来源稳定，guard0、无foreign，8片都实际加载了当前改动模块，全部子进程已回收。

本次同批1414项在此前串行完整r2中的case计时合计665.410秒，与后续并行墙时比较，表观约5.35倍、缩短81.30%。这仍是非同期比较，不是同步A/B；与前次496项的两worker试跑范围也不同，不能宣称直接测得8对2的倍数，不能外推8258项完整范围。累计CPU833.871512秒，整轮平均6.701核；33.653秒窗口约7.242核，部分原链等待使八worker不等于全程八核满载。短窗口系统iowait约0.193%。所见聚合RSS最高约2.053GiB、各进程已观测峰值水印合计约2.304GiB，单片最高已观测约329MiB，最低采样MemAvailable约6.387GiB；这是运行中离散采样，水印之和不代表同时峰值，也不能证明完整scope的最终最坏内存。

独立只读核验及原CPU／内存／环境采样为 `verification/gen43_parallel_eight_pilot_monitor_r1/verification.json` SHA `af20250b0b33906b628080a888d6d7254f267e4a9be3f9c6281d45e1ad7d9f81`。本轮只运行有限pilot，`full_regression_passed=false`；当前release唯一完整8258项证据仍是串行r2 ac2a76cc…，没有为了测速重跑全套。后续真正修复的完整回归须显式绑定该代生产源码／新增测试、原288文件与8258项计数、每片隔离与最终完整汇总，不沿用GEN43硬编码来源来批准另一代代码，也不把pilot当发布验收。

用户视频原件及六采样、真实资源效率偏好、原两worker结果、前节完整G43实物失败／手动恢复均原样保留。八worker运维验证不修复49.8mm不足52.625787mm的预抓取开口问题，不构成新的下降闭爪权限或实物成功。IDE根AGENTS资源约定继续：利用可用计算资源，同时为在线控制保留余量；日志仍写SanStand，不上传GitHub、不改控制／生产／测试，也不因本节另启测试。本次先备份读回再写，回执目录为 `maintenance/gen43_eight_worker_document_update_1792302597087901181`。


## GEN44 当前实测CAD与下一段补偿路径的契约修复（2026-10-18 UTC）

本节更新前文“只在预抓取纠偏停止条件中加入恒残差aperture”的后续方向，保留G43原failure、真实11.122→9.988mm响应、原视频六采样及两／八worker有限pilot全部记录。原49.8mm开口与52.625787mm计算均正确；关键是后者假定“当前笛卡尔刚性残差原样带到最终contact”，并不等于将实际重新规划的下一段补偿轨迹。早期GEN44 r1将此投影提前设为硬拒绝的候选已撤回、未部署，见 `verification/gen44_stage0_rigid_projection_withdrawal_r1/result.json`（SHA `0c8666a086e531e6ee3910a349de500574663c58a67f32476200959fd8095b01`）；原红结果和备份均保留。

同一固定union在该jaw-line的宽约40.895925mm，含原每侧0.5mm fit仍可放入49.8mm；恒残差投影把区间中心偏到5.364931mm，故对称开口计算为52.625787mm。这证明原假设下不够居中，不能独自证明后续独立对准路径不可行。原预检中的held-approach独立解为 `[4,0,-18,16,0,-32]` count，预测位置误差4.390718mm；其后补偿contact的原完整曲线审计也通过。它们是原条件预测／审计，历史MoveIt轨迹数组未录下，不能当成实际未来反馈或实物成功。语义复核 `verification/gen44_rigid_projection_semantics_review_r1/result.json` SHA `c288cdead772d488bcac07bdbd2cc5b8ec4eb53e0e864782541b7efa608f3b8b` 保存这一区别与原数值。

最终候选只改变三个生产文件：`measured_contact.py` 新增当前非接触stage有限CAD检查，`contact_execution.py` 绑定原签名计划／固定几何并保留旧rigid投影为诊断，Task在stage0／1且七个原补偿flags均为严格True时才使用新契约；缺项或非bool配置沿原aperture门。补视和初视继续复用同一补偿执行流程，不另建运动分支。实际当前CAD、支撑／目标碰撞、物理开口范围与新鲜SDK／模型／epoch／authority仍为硬门；真正下一段held-approach及compensated-contact仍须原完整路径验证。stage2闭合前实测开口、接触重叠和高度门保持，未扩大开口、到位门限或单次episode预算。当前CAD通过明确 `future_path_checked=false`／`execution_authorized=false`，不是路径或闭爪凭据。

来源以 `verification/gen44_full_preparation_r9/candidate_manifest.json` SHA `48aa802a09bd81f126d76dbb7dc11520b8cbb387024edd91150e5f447c1016a4` 为准：1040来源＝GEN43基线1036＋两份新测试／两份小fixture；旧288测试文件逐字节未改，新增22＋9共31项。三个生产SHA依次为measured `cd6d6535…`、factory `67c617f0…`、Task `87627271…`；完整摘要和来源映射保存在独立审查 `verification/gen44_independent_release_review_r2/result.json` SHA `b7e3bbff7b711ea8c0d5172b2006e55b52b0cd498bb31976cb61bd81f7b32f37`。runner `bc58605c…` 继续用冻结guard，并按实际模块 `__file__` 捕获Task别名，之后仍严格核对绝对路径和SHA，不以模块名字冒充实际加载。

已正式通过的本轮针对性检查为 `verification/gen44_complete_focus_r3/result.json` SHA `d2553c880eadd2ea366f043928cf44d9bdaf4dd08e196ef8b931f2e9e8c6064f`：69／69、0F/E/skip，scope完整、来源稳定、guard／foreign为空、三生产模块均实际加载；范围为新22＋9和原GEN37 aperture38项。新整链测试使用明确模拟的MoveIt／服务／反馈提供者，实际运行原Task→gateway→连续有限CAD内核，坏路径／撤权／反馈失鲜和最终窄开口仍拒绝；模拟执行不是实物运动。较早72项断言含原GEN37整链12项虽全过，但整体因分片Task别名加载审计未满足为false，不能改称正式green；原525项中5F（新内核漏必填参数）与全部原结果同样保留。后续已补齐参数和真实文件来源捕获，本69项结果不替代完整回归。

本检查点 `verification/gen44_full_parallel_r2/` 正执行8worker完整290文件／计划8289项，尚无最终result，不能写全量通过、已封版、已部署或实物成功。封口helper已只读复核，精确绑定r9／runner／1040来源、完整用例身份、执行plan SHA、8片worker／原始XML及boundary／来源／bootstrap，并禁止改旧288测试；独立回执 `verification/gen44_independent_sealer_review_r1/result.json` SHA `1e1633579c2612a9b9c36326826baf36bad5d8b31cb63a9fad17a5fd589083c7` 明确仅静态通过。只有完整回归实际通过并封口后，才可沿审定manual idle、active50控制不变的四消费者重载／七硬件GUI保留流程继续；真正抓取仍需新鲜现场、SDK、同目标与实际完整路径验收。当前运行版本／G43 failure以原部署和实测回执为据。

本次仅追加本节、外盘同名镜像和问题索引；原件先备份并逐字节读回，回执目录为 `maintenance/gen44_contract_checkpoint_document_update_1792304161724843490`。没有因文档维护另启测试、执行封口或加载，不改控制／源码／helper／测试，不上传或清理代表资料，不读温度或发运动／失能命令。


## GEN44 完整8289通过、正式部署与G44启动检查点（2026-10-18 UTC）

本节替代前节“完整仍运行／未封版／未部署”的当前进度，前节仍保留为当时检查点；G43原failure、原视频、有限pilot和所有早期红结果不改写。`verification/gen44_full_parallel_r2/result.json` SHA `65db4b69c47c18853ab9982839a90d68aa82c6f4b083ce6e64fa30d1a3d1d2b1` 已正式passed：8289／8289、0F/E/skip，290测试文件／1040来源，8worker墙时376.104552秒。旧288测试文件字节及8258用例身份精确保留，新增两文件22＋9项；来源稳定、完整scope／XML一致、无边界／foreign或残留进程。独立监测 `verification/gen44_full_parallel_independent_monitor_r1/result.json` SHA `fae2598af6dc141c469dbf463fec5e88c46b9abcdf21a98cf560f3379fcc1c05` 再次解析每片XML与边界、旧文件／新用例和全部当前来源，结论通过。本轮是新修复的必要完整回归；此实测墙时不构成与GEN43串行范围完全相同的同步性能对照。

封版 `verification/gen44_release_manifest.json` SHA `2eb171e276e9c4360d17061d695f610475d8fcd72218774fe1b34ca9fae7938e` 已生成并核验。该不可变release中的 `runtime_deployed=false` 是封版时点快照；随后真实部署以 `gen44_runtime/gen44_runtime_deployment.json` SHA `74622225a0223f0e4d7aab2d444c6e22dbb3c92e83426d9a4d4d99c447cec40d` 和 `deployment_finalization.json` SHA `68b41d7abaf1928a9618cc8aa28f823c94ae72cba25befd43fef594715e44f61` 为据，两者均正式通过。task／remote／unknown perception／motion gateway四个geometry消费者已刷新，gateway仍由原父进程重生，七个硬件／相机／GUI进程PID及start_ticks保持；部署验收窗口为manual idle、task／actions inactive，权威control仍active／revision50且未改动。该空闲加载验收不等于之后抓取全程保持manual，也不证明物理夹持。

新实测G44记录为 `grasp_records/20261018T062015.472638Z_df36d0775e4d4fb4a8b3baa949267488/`，以observe_return、generation4启动。在已核启动／运动提交窗口中，一次补视完成，接触计划 `da0c731f7b05ed1c022e0ce0` 已接纳并进入近场预抓取运动。`verification/gen44_actual_handoff_monitor_r1/snapshot_1792304564132194674.json` SHA `869368dcadaff213540546cb02cbdf916cb8e43af7bb3db7a4e5aa1cd1d4b514` 保留该时点日志前缀、plan接纳和MOVE_PREGRASP事件，明确未宣称终态。预抓取初始重定时83.372秒不是最终提交时长；最终已提交轨迹摘要 `d135d48…` 的duration为126.174秒，`controller_reference_time_scale=1.513383`，按root与独立监测的更正保留这一区别。这里只记录上述已核窗口，尚未据此取得新stage0通过、下降／闭爪或实物成功结论，不推断后续终态；后续以新回执另行更新。

本次三文档先备份读回，仅追加正式full／部署与G44检查点，回执目录 `maintenance/gen44_deployed_checkpoint_document_update_1792304757016291476`。1040份封版源码／测试保持冻结；本次文档维护未另启测试、采样、封口、加载或运动，没有改控制、录制原件或云端历史。


## G44 已封口失败：pose0软偏好纠偏反增，尚未到新stage0（2026-10-18 UTC）

前节G44启动／预抓取提交窗口已由实际终态补齐，原窗口和126.174秒最终提交时长不改写。`grasp_records/20261018T062015.472638Z_df36d0775e4d4fb4a8b3baa949267488/` 已closed／failure；接触计划仍为 `da0c731f7b05ed1c022e0ce0`。一次补视、接纳计划和近场预抓取运动已完成，首个未完成交接是“单次pose0纠偏的真实测量结果→到位验收”。1792304685.0911秒Task报 `PREGRASP_COMPENSATION_FAILED`，内层为 `PREGRASP_NO_CARTESIAN_PROGRESS`。独立终态报告 `verification/gen44_actual_handoff_monitor_r1/result.json` SHA `aa4ea542be4d44ac0e4b5a599e44841ce2782ab88f7b7771a3fe34ff91a78709`／seal SHA `c386f14a355a11fa0a2aa8a4c495b5efd158a7be9ce8e0d50f1f0b8692cb5a05` 绑定原record结果、真实提案／响应、同计划连续路径audit和精确日志行。

本次原预抓取补偿起点为9.284625mm／4.282593度，已在原hard10mm／5度范围内；原soft6mm精度偏好仍驱动一次held-axes纠偏，预测到8.932615mm。实际命令 `[2,0,2,-2,0,-18]` count，实测变化 `[0,0,2,0,2,-18]`，有界方向响应通过，但位置误差反增至9.541368mm（+0.256743mm），方向增至4.896642度。虽然终点仍在hard范围，原 `pregrasp_feedforward.py:140–148` 先核真实进展，按其未改变谓词正确拒绝，不能以终点hard范围内把已执行坏步改记成功，也不能重用已consumed episode或扩大预算。

本次尚未执行GEN44新增stage0当前CAD门、held-approach、contact下降或stage2／闭爪，实物夹持未成功；不能把此失败归给新stage0或视觉firstloss。较早候选碰撞已被后续计划接纳取代，运动后视觉撤销不是Task终态首因。最终轨迹时长的原提交行和相邻完整audit已保存在monitor的 `gateway_exact_evidence_lines.json`／`same_plan_continuous_trajectory_audits.json`；126.174秒及time_scale1.513383已由正式终态证据确认，83.372秒仍只作为初始重定时解释。原失败录制／结果受保护，不恢复运动、不清理或上传。

后续仅完成只读设计审查：预测器 `allow_already_converged=True` 已会在原hard范围零步，而执行器对pose0仍以soft6mm决定是否发guide，停止策略存在差异。最小候选方向是在完整GEN44七项strict-True fresh held/contact路由、unknown固定contact pose0中，提交前已满足原配置hard阈值时复用原fresh／authority／reference再验的零步返回；非完整路由保留历史偏好，pose1仍最大6mm和完整路径、stage2保持原硬门。已提交动作的progress／响应谓词、原预算和失败结果不改。设计回执 `verification/gen44_following_route_hard_stop_design_review_r1/result.json` SHA `09d16cdc51e7f00e52599d90316de50115260980dcf65fe7417192eb8d1586a9` 只代表设计通过，本检查点未实施／测试或部署该后续修复。三文档先备份读回、只追加，维护回执 `maintenance/gen44_terminal_failure_document_update_1792305238503862692`；封版1040来源仍保持，未另启测试／ROS／运动。


## GEN45 视频2对照与动作前hard停止候选：尚待完整验证（2026-10-18 UTC）

用户第二份视频 `/home/zhuyupei/Videos/d5163102c3c2193bb1cd610d7bbb671f.mp4` SHA `cc6f771e128906fe2cbf46a17180256a98e21e24e193ee44b5f320d19e3422ad` 已按0／40／85／130／164.5秒五采样与G44记录对照。`verification/gen45_user_video_review_r1/manifest.json` SHA `45a8096b5a59f390e0dc92163377eb9af149864648da637a0685a914d456c788` 保留原件／样本来源，后续 `review.json` SHA `21292060c404c9ac0127cb5dbd3a61adac586f51d3da4a20f057d1b4cb64f875` 已完成直接画面对照，替代manifest最初pending的审阅状态。可见夹爪逐渐对准盒子上方，末帧仍张开；视频支持大体路径对准与未最终下降／闭爪，斜视和未标定尺度不能证明毫米级准确或作为新运动许可。G44仍以已封口 `PREGRASP_NO_CARTESIAN_PROGRESS` 失败为准，未到新stage0、下降或闭爪，不能写实物成功。

前节“尚未实施”的设计状态现更新为仅三生产候选已落盘，完整验证仍待最终实际回执。GEN45基线 `.runtime/gen45_baseline_source/manifest.json` SHA `7cb4ed47b1c2f0e43fc3309ef0c4e5fac9c23a50ce37cbb89c52bbb0ffff8d00` 固定GEN44的1040来源／290scope。`contact_execution.py` 提取原七flag strict-True纯predicate，Task原静态方法委托同一判定；`pregrasp_gateway.py` 仅在完整route／unknown contact pose0、动作前已满足原配置hard阈值且未提交时，复用原第二fresh反馈／reference／owner／epoch／model再验的零步返回。原soft preference配置合法性仍检查，缺失／不完整route保留历史guide行为；已提交反增动作的progress失败、pose1最大6mm及后续完整路径、stage2开口／接触／高度门均保留，不补预算或复活G44 episode。

生产SHA为contact `b0dc6637…`／Task `adde5cba…`／gateway `e6ef0dc7…`，其余旧来源与旧测试字节未改；精确diff／AST提取等同性回执 `verification/gen45_minimal_hard_stop_implementation_r1/result.json` SHA `c8448d7582987dd98cea36e34dc1af8131398c18e043146049936ba02d7a0de8`。本检查点未取得完整GEN45通过、封版、运行加载或新实物成功证据，不能以静态审查或GEN44的8289绿结果批准此候选。新零步只证当前hard到位，下一段fresh held/contact完整路径仍可合法拒绝。独立资源monitor／XML来源与PGID终验helper已准备，运行后才补实测数据；不以计划并发或短样本冒称完整资源覆盖。三文档仍先备份读回、只追加，回执 `maintenance/gen45_video2_candidate_checkpoint_document_update_1792306288654550855`；本次未另启测试、采样、ROS或运动。


## GEN45 完整8475通过与独立资源／退出终验；实物修复仍待验证（2026-10-18 UTC）

前节“候选尚待完整验证”现由正式完整回执替代，原检查点、视频2对照和G44 closed failure均保留。`verification/gen45_full_parallel_r1/result.json` SHA `7cf48fff317b39aa8d7e2960a24557c828615d25e9a2b8fcf9da8218af26097e` 已passed／full_regression_passed：8475／8475、0F/E/skip，298测试文件／1044来源，8worker墙时363.441586秒。原290测试文件字节及8289精确用例身份完整保留，另有原来源内六项补充148例、新两文件34＋4共38例；supplement和new均逐份绑定同一冻结source／runner的guarded collection IDs，未把原来未执行的旧专项冒算到历史8289中。完整manifest SHA `7ebe2d546e8a59b0056dde688700c0c241d7b0ca6a0d1e79f866d9c03d7baa4a`、plan SHA `67c375fd778207d75bf07a4871d94ca773204a44be85e2cd4eea5700d41414d0`。

独立终验 `verification/gen45_full_parallel_independent_monitor_r1/result.json` SHA `3f38c75d3c70d7a529ab8aed8580b7d82bd8140ac703354689d56f172e1ba0ac` 再次独立解析全量与八片XML、原始boundary／log／provenance／bootstrap，核全部1044当前来源与仅三生产变化（Task／contact_execution／pregrasp_gateway），以及每片记录的PGID82896–82903全部已退出，无匹配运行进程或残留。独立资源before／after样本相隔5.099620秒，两端均1coordinator＋8worker＋8pytest；窗口pytest CPU合计约818.69%／8.19核，RSS合计约2.02GiB，MemAvailable约6007.52→6006.86MiB，系统iowait约0.1984%。短窗口／jiffy计数不代表完整CPU曲线，RSS不是全程峰值、系统iowait不作单测试I/O归因；当前与GEN44历史范围不同，不宣称同步A/B加速。

本节只确认GEN45完整离线修复与独立终验已过；封口和空闲加载仍须各自实际回执，之后的新stage0、fresh held/contact路径、下降／闭爪和实物夹持仍待真实验证，不把视频2的对准画面或模拟整链当实物成功。G44原已提交反增失败及已consumed episode不改写／不复用。本次三文档先备份读回、只追加，回执 `maintenance/gen45_full_independent_document_checkpoint_1792306747462163225`；未因文档维护重跑测试或发ROS／运动。


## GEN45 正式封口完成，空闲加载尚待实际回执（2026-10-18 UTC）

在前节8475全量／独立终验通过后，`verification/gen45_release_manifest.json` SHA `061761623447dee55be6a989e34ad7738c3015a186b63e2ba17ddb0aa1fff85f` 已正式封口，绑定298测试文件／1044来源、精确完整结果和静态／独立审查；本检查点1044来源再次核对相同。源码／测试／7个加载helper与CLI均冻结，不因封口重复完整回归。root正按审定manual-idle流程预检，GEN45四消费者加载和最终化尚待正式回执；release中 `runtime_deployed=false` 是封口快照，此处不提前记部署或新抓取成功。视频2对照、G44未下降／闭爪与原progress failure保持，实物修复仍未验证。本次三文档先备份读回再追加，回执 `maintenance/gen45_sealed_document_checkpoint_1792306801668542042`，未修改源码／测试／控制或发ROS／运动。


## GEN45 正式部署完成；G45已启动，实物结果待实际回执（2026-10-18 UTC）

前节“空闲加载尚待回执”现由正式 `gen45_runtime/gen45_runtime_deployment.json` SHA `abc920b62a2ffb6041108b7390bb1eb8f3bc88822506abd01e02e362e302f1b1` 和 `deployment_finalization.json` SHA `1c68bf05401f468421951405dad7c105ee2f8c286e0fd18c07d732d042b55474` 替代，两者均通过。task／remote／unknown perception／motion gateway四消费者更新，七个硬件／相机／GUI原PID及start_ticks保持，gateway原父进程不变；部署验收窗口为manual idle，权威control active／revision50未改。完整8475／298／1044及sealed `06176162…` 的结论保持；release中deployed=false仍是封口历史快照，实际加载以本次部署回执为准。

root随后完成新鲜现场、实际图像审阅与readiness；`gen45_runtime/grasp_readiness_r1/result.json` SHA `f8785a029834a38814f6024fdc8f00750546845be3b3b3da6db44fd89ab0621d` 为20个SDK样本、最大关节变化0，结合既有授权继续执行，没有新造用户hands-clear确认。G45已启动记录 `grasp_records/20261018T070056.706765Z_9d704cdd7a93474ea90deecc79af09ce/`，启动索引 `gen45_runtime/grasp_scene_r1/active_record.json` SHA `39c6fd8224ed3958152e01108e52e261457b5a1b901458b3469db1129affa674` 固定本次record身份。本节只确认部署和启动，不据此记录stage0到位、下降／闭爪或实物成功；后续以实际封口结果与测量另补。G44原失败、视频2对照及实物未验证边界继续保留。三文档先备份读回、只追加，回执 `maintenance/gen45_deployed_G45_started_document_update_1792306937882318869`；本次文档维护未改源码／测试／控制，未另启测试、查询温度或发运动。


## G45 closed failure：旧私有等待父契约到期，尚未到GEN45零步或contact（2026-10-18 UTC）

前节“已启动／结果待回执”现由 `verification/gen45_actual_handoff_monitor_r1/result.json` SHA `bfbf0814806d899a0b8bb1f46d777f93b14e36c879945f769b6964a3fa10fd7f` 补齐：G45 `20261018T070056.706765Z_9d704cdd7a93474ea90deecc79af09ce` 已closed／failure。selection generation5、target_epoch4／g1-t4、session `1c1c3af8c70bdbe1f1bd5f335bd9887f1f57d247ed0f5e9a33d47509b2dd56f3`，实际观察plan `c1808af6064ff6c8d282826d` 提交25.846秒并完成，端点复核双ACK qualified=true，随后进入qualified_station→nearfield contact plan等待。GEN45 pose0 hard零步、GEN44新stage0、held approach、下降／stage2／闭爪均未到，不能用本轮评价其实际通过，也没有实物夹持成功。

新增封口非图像证据先于表层Task错误：`verification/gen45_station_owner_messages_r1/result.json` SHA `4789a146c87e05484e918e18fc9c337521593d05801c52db7048e025cb6c3994` 在原bag前后SHA不变的白名单内抽取688条；`gen45_station_owner_timeline_r1/result.json` SHA `76f25f04103826ede6d0f48e72c6a071ea19df8f18a490c28c46b03da13a5c82` 对原纯validator核验。首条hard geometry header为1792306920504162788，明确报 `TARGET_LOST: station computation wait: station private pending: station_compute_wait_expired_or_future`。旧parent source1792306915498465299的identity_deadline1792306920498465299刚过5.697489毫秒；此前最后公开READY source1792306920164707660／receive1792306920478648424与旧parent完全同binding，原recovery_chain包含该parent，首hard时其geometry仍余460.544872毫秒，identity仍余4660.544872毫秒。旧parent后已有16条同绑定READY传输到达，失败前公开manual=false／session／lease／phase未变；这支持旧私有等待和新来源接纳顺序问题，不能推断物体真实移动。bag接收顺序不证明remote callback已经运行或真实object／mask／status完整join已接纳，完整因果仍须离线回放确认。

其后request15在1792306920.585752输出status／drop `TARGET_EPOCH_STALE`、内部异常 `TARGET_LOST`，Task在1792306920.620709因 `station_task_owner_changed` 失败；视觉unknown firstloss在1792306920.729402才出现。stream request generation7与selection generation5是不同命名空间。只读源码链为private_pending入口先验证旧reference→过期调用全局station retire→unknown identity retire／advance target epoch→取消pending request；因此metrics标签或晚到视觉firstloss均不能单独作为物体移动证据。最小后续方向是核对旧privatework与当前station生命周期，并让真实新鲜完整三源在原owner／clock／feedback／recovery门内先接纳；已过期私有work不能发布或凭链延长原5秒期限。当前尚无该问题的新生产修复／回放验证，不放宽Task owner、身份期限、真实进展或后续path／stage2门，不增加预算／重启失败任务。

GEN45的8475完整离线通过、正式封口与部署历史保持；它们没有预先覆盖本次新时序失败。root正在处理失败后手动恢复，本节没有引用完成回执，不提前记恢复完成。原G43／G44 failure、两段视频和有限pilot、前运行窗口均原字节保留。本次三文档先备份读回并只追加，回执 `maintenance/gen45_closed_failure_document_update_1792307464319875626`；1044封版来源保持，未改生产／测试／helper／控制，未执行测试、ROS、运动、温度查询、上传或清理。


## G45 首因定位边界补记：私有入口异常不唯一指向当前旧pin（2026-10-18 UTC）

上一节关于“private_pending先验证旧reference→过期”的源码路径是待回放检验的分支，不能仅凭首条 `station private pending:` 前缀认定最终抛错在入口最前的validate_contract，也不能凭pending geometry携旧parent就断言当时active global reference未推进。该前缀覆盖整个input try／except；内部clock notice、历史accepted gap、READY gap recovery、pending fragment及直接reconcile均可通过嵌套父契约校验抛同一个 `station_compute_wait_expired_or_future`。已逐项只读枚举，独立审查 `verification/gen45_private_pending_epoch_static_review_r1/result.json` SHA `b4dd4daf07c8e25647e619530b9f066e90fbd84aec5131090719625d1065bcbd`，当前明确标 `exact_throwing_contract_and_missing_join_cause_isolated=false`，未批准修复。

追加mask descriptor证据 `gen45_station_mask_fanin_r1/result.json` SHA `adccc58c46fcbab81efa90e4264b0d4888aaf1e5fcd432f1f95e747c449fdd7a`：33条READY均有同source detected object与非空mask，normalized SHA／shape／frame与status精确匹配，旧parent后16条亦齐；最新bundle在recorder于1792306920478912353齐备，距旧parent截止仍约19.55ms。它们没有feedback_gap_recovery／discarded等声明，仍不能把“bag三路已到”直接替换为“remote回调已接纳”。须由逐条回放记录当前reference、private rows、实际validator参数与异常stack，区分旧历史通知过期误杀fresh owner和真正当前身份到期，不先按某一种假设实施。

锁只读审查亦未发现本次8.378秒准备被GEN42重新包进整段stream／geometry锁：重registration／enclosure在capture／CAS外；worker只持mode_work，入站三路不取它。本request在tabletop候选返回后的9498检查失败，尚未到WSL／MoveIt，故不能归因于此次MoveIt precheck。实际调度／callback滞后原因仍待回放；原5秒绝对／单调门、Task owner和旧worker不可回流条件保持。G45 closed failure及未到零步／stage0／contact／闭爪的事实不变。本次仅追加澄清、原字节备份读回，回执 `maintenance/gen45_failure_inference_boundary_document_update_1792307868353081564`，未改生产／测试或执行新测试／ROS／运动。


## GEN46 全任务资源检查点：诊断与冻结输入缓存仍为staging（2026-10-18 UTC）

用户最新资源要求已写入项目根 `AGENTS.md`：优化覆盖相机采集、感知与形状推断、配准、候选与路径规划、执行反馈、录制和上位机流畅度，不能仅优化离线回归。应以实际任务阶段wall／thread CPU、内存／IO、队列及消息延迟区分计算和等待，冻结输入的独立计算才采用受控并行；实时控制和现场反馈优先，不盲增线程、不占满核心，也不改变温度不查询、SanStand local_only及原运动authority／时效规则。空闲资源样本不代表任务负载。

G45仍为已封口failure，尚未定位实际首个throwing contract或真实callback调度，未批准fresh-registration bridge，也未改变原5秒／单调期限、owner、Task取消或late-worker门。原始33组status／ObjectPose／mask及120条SDK的真实callback回放 `verification/gen46_g45_exact_callback_probe_r1/result.json` SHA `26d63a79a294493f9be78df16b54be0a1df2cdf42e3d444186131e5b178a59cb` 正常推进至最新reference，未退役；其初始owner显式预绑定，request15只有outstanding元数据，没有真实Task／worker，不能替代历史现场调度。加入原prepare的有界counterfactual回放r5已记录geometry／box／tabletop完成及205次callback，reference未倒退、未复现原private-pending过期前缀；worker在原9498检查因SDK变旧取消，完整prepare未验证。r5 result SHA `e87a586fbe13721fa3bc156f3c2bf306fe055be10df1725c55b34dce437834eb`／trace SHA `5d72684999e4cdaab85499f8a39299d8edd333f332b6cd1701b8b5e5631175d9` 保留这些范围；其尾部bag身份核验仍有helper命名遮蔽错误，r6亦有sleep helper错误，均不改记整体通过。该counterfactual并非精确历史private CAS或callback排程。

GEN46请求局部profile候选为取消前已完成／当前失败阶段保留wall和thread CPU及exclusive时间，覆盖参数、几何登记、tabletop、生命周期检查、remote input、predict与postdiagnostic，不吞原异常或延长预算。r3将成功profile放入 `PreparedPrediction.request_preparation_profile` 独立默认字段，保留全部旧位置参数顺序、remote_diagnostics／remote_performance及原stage timing内容；坏诊断降为不可用、partial历史ticket采用NoOp，原typed取消对象／code和request隔离保持。`verification/gen46_runtime_profile_candidate_review_r3/result.json` SHA `23f0a1dd5d92ac8e9cf488c6af3f926b376068eb7773cc3c5c27b2cac6066a6a` 的31项离线focus通过（1.33秒、0F/E/skip、边界0），范围是实际候选方法／dataclass／worker诊断块加显式provider。原集成r1的873项中872P／1F，SHA `7b72d47cdbd4021e233d337da16d034880526bafb5e06f3a557e49af655ff211`，仍保留为红：旧test只去除原timing键后比较两请求diagnostics，被r2新随机计时键破坏。r3已消除该机制，正式旧模块集成仍须另验，31项不冒充完整回归。

另一个已量化候选是冻结RegularBox属性读取缓存。纯tabletop generation单次对照 `verification/gen46_g45_frozen_tabletop_comparison_r1/result.json` SHA `41064c3e69050c92edb7cc6aa14b9dd8601c839377cf4d3d4b790fa2ded63943`：5.028636→0.585089秒，thread CPU 5.027897→0.585075秒，约8.59倍；14个候选、全部audit／diagnostic及递归typed签名canonical字节完全等值，SHA `b4b289c397abf7eda9ccbf8d3e6016976e616ef806219cf6eebbf9e380ce4052`。json.loads调用仍2757次，解析UTF8字节220107852→17551898。仅此同一反事实冻结输入、每variant一次原pure generation；导入、model／cache constructor、restore、pin hashing与序列化不在计时内，不能称历史G45或完整实际任务8.59倍提速。`verification/gen46_cache_integrated_focus_r1/result.json` SHA `99e50a0c41ca4e5055adf61b9e98faac3dfb7c25c4d2727165ab57574dceb579` 为87P／0F/E/skip、5文件／5worker、3.017815秒、边界0，仅证明该cache候选的限定专项。

本检查点combined GEN46仍在独立staging整合，项目1044份原封版source逐字节保持；没有正式GEN46完整回归、release、部署或新实物验证，不从专项或反事实收益外推后续成功。G43／G44／G45失败、两段视频、有限pilot和此前运行窗口原字节保留。三文档已先备份并逐字节读回，本次只追加，回执 `maintenance/gen46_staging_resource_document_checkpoint_1792310670964392191/`；没有改生产／旧测试／控制、启动ROS／运动或查询温度，也未上传／清理资料。


## GEN46 完整8545通过并封版；部署与实物仍待实际回执（2026-10-18 UTC）

上一节staging／完整待验证现由实际安装后的来源与回归更新，原红项及历史检查点不改写。最终 `verification/gen46_full_preparation_r2/candidate_manifest.json` SHA `d2a2dd1bd00c8ea3899a630b1b0b46f85cceb2920066f7d447d9377042a552bc` 固定1050来源／301文件／8545项：原298文件字节与8475精确用例身份保留，新增三测试实际收集31＋29＋10。新增profile测试的邻接workspace旧类读取已在正式full前移除，改为来自冻结GEN45基线的26字段顺序内联；只改新测试，未改旧298份。独立生产／runner／七idle-helper静态审查 `verification/gen46_independent_release_review_r1/result.json` SHA `96390f8d2ead0a25ff1be8de2bab02bae85329ed6d28402be6c9c154e6cd4d48` 绑定全部1050来源和18审查文件，无剩余阻断；其full_regression_passed=false是回归前历史审查时点，正式full由后述独立结果决定，旧回执不覆盖。

首次 `verification/gen46_full_parallel_r1/` 只生成plan和launch_resource_budget，8worker请求在启动时被资源预算拒绝：当时内存容量只允许7worker，execution_resources_sufficient=false，未启动测试／无full结果，不能写0失败通过。其plan SHA `f7443dcfc28f5ddb61fae7b59c79a90925a63c749cba056a3936beebf21670b0`、预算SHA `aea54a8ff74219cdd6633bb301860908cefd324db0b291858181a37a7668f1b6` 保留。随后按真实预算使用7worker的 `verification/gen46_full_parallel_r2/result.json` SHA `caab493214e4efaf54969048af0b0afe8e0a8a6ccc2b6486077abb938f09bc00` 正式8545P／0F/E/skip、301文件／1050来源，耗时329.950620秒；外部边界为空、来源稳定、无重复／遗漏／额外case，所有owned进程组退出，无残留。

独立终验 `verification/gen46_full_parallel_independent_monitor_r1/result.json` SHA `cc2a827d6232a864ef5799c3ed7b29f516e6577e6240c7ed1e1283be4626522d` 核七片XML／边界、全部来源、历史298／8475身份和子进程回收通过。两个约4秒离线窗口实际为7worker，CPU合计约7.20–7.33核、RSS约1.85–1.93GiB、系统iowait约0.17%–0.61%；它们不是全程峰值、设备IO归因或实际任务负载。相对旧GEN45的耗时不能直接归因为cache收益，worker数和scope也不同；前节5.028636→0.585089秒仍仅冻结输入pure-generation对照，不外推全任务提速。

正式release `verification/gen46_release_manifest.json` SHA `97eda3daf5a958245911e59d73a45b141089b5839f2c9cccc908ec6da3d152c2` 已封版，绑定本轮full、静态审查、runner和helper；其runtime_deployed=false／physical_grasp_verified=false是本次封口事实。截至本检查点root正做只读部署预检，尚未取得GEN46加载／最终化或新抓取回执，不能将离线全绿写成已部署或实物修复。G45原closed failure、实际throwing contract／调度未明及未到零步／contact／闭爪事实保持，未批准freshbridge；GEN46包含性能优化和诊断，未据此解决未知历史时序首因。

下一实际任务的只读 `/proc` 资源采样器已备妥，helper SHA `5f01fa8c9d80fc51cc47790535000b221acc18d81cda0acaf0d44a137dee1560`，原1Hz／每5点线程、低负载边界保持；等待明确新record或capture-start通知后才采样，按记录开始／阶段时间区分idle与任务窗口，不调用ROS、设备或温度、不修改线程／控制。当前尚未启动实际任务采样。三文档先备份读回并只追加，回执 `maintenance/gen46_full_sealed_document_checkpoint_1792311652345231555/`；1050封版来源和旧证据保持，本次不重复回归、不执行加载或运动，不上传／清理资料。


## GEN46 已部署；G46在prepared身份交接失败、未启动Task，GEN47最小修复仍为副本（2026-10-18 UTC）

前节“部署待回执”由正式 `gen46_runtime/gen46_runtime_deployment.json` SHA `2dd851d9eec6dda6c6982a83ce63900350df812c20ae24519c846d2a652b5b0a` 和finalization SHA `11feffa82421350c2683e7eed4dd63ea59572604d5a4ca2bb8a917db35377cf0` 补齐，两者均通过。四消费者刷新、七硬件／相机／GUI保留、原gateway父进程保持，manual idle／control active50／selection与epoch规则未变；随后在原持续授权、新鲜图像与20SDK／delta0 readiness下启动G46 `grasp_records/20261018T082324.296405Z_e6c7310244df4038b13d663c75a90d2f/`，selection generation6。前述8545完整回归、独立静态通过和release97eda…是当时真实结果，不能据此预写实物通过。

该记录现已complete／failure、recorder_closed=true，wrapper／runner返回3。终态monitor `verification/gen46_actual_handoff_monitor_r1/result.json` SHA `55296ec3bbef1b4ec91a529b5149b1e3a95d48ecd7234039e68804f903e27b13` 核89个completed request，其中87条同一 `ACCEPT_FAILED`；首条1792311815.698848、request2／stream generation3／target_epoch4。其异常 `observation view request, camera, handeye or source points changed` 来自原严格view-source gate，不能照字面推断真实camera／handeye或物体改变。实际新增profile逻辑在独立观察helper已经绑定原prepared后，再用dataclasses.replace生成新prepared；原guard要求缓存绑定对象 `is prepared`，因此正确拒绝这个替身。原fixture／旧测试未覆盖完整Mode prepare→绑定→accept对象身份链，导致GEN46离线绿仍暴露这一新回归；旧红／绿回执保持原字节，不回填。

首个未完成交接为“prepared observation owner binding→accept source identity check”。Task完全没有启动，既未接纳观察或接触plan，也未出现观察运动、pose0零步、新stage0、held approach、下降、stage2或闭爪；不能写Task FAILED或实物成功。station private-pending新catch诊断计数为0，本轮尚未到G45原qualified-station失效点，不据此认为已定位或修好G45的具体throwing contract／调度。root已按expected generation6恢复manual true、GUI ACK且任务／动作inactive（SHA `7c936278…`）；确认runner先退出后，仅SIGINT本轮exact wrapper结束录制，stop receipt SHA `90a42a83…`。这不是用户请求暂停，也未撤销持续授权，未发运动、温度或失能命令。

实际 `/proc` sampler在确认记录闭口后以自身STOP文件正常exit0：`verification/gen46_actual_task_resources_r1/result.json` SHA `6130253765d9337990df3f9301144687fb60a5efd4108b02cdb080b65dfe726e`，506点／523.071818秒，原样本SHA `cc3c5cb33700e23d251bcff7b16765705cea3d1df227de0d14b1c14572ab861d`。final分析 `analysis_final_r1.json` SHA `8a53da2e3c17cadfd5c0b6801b8fc62456220ccd4bfab8e95844dee4a180550a` 按MODE_ATTEMPT minimum1792311806620096921、manual GUI true ACK1792311972898002147、record闭口08:29:24.899212 UTC分成94／161／185／66点四窗口：启动／候选准备接纳重试／manual后封口等待／闭口后空闲。单核100%口径下，remote平均9.24→106.12→9.18→8.81%，GUI约44%、相机约41%–44%、move_group约1.7%–1.8%；该窗口不覆盖运动／contact全任务负载。观察器CPU17.5998秒，约单核3.3647%（12核容量0.2804%）；间隔p50／p95／max为1.025／1.081／1.098秒。仅19身份，没有独立recorder画像，不能据此量化rosbag CPU／IO或宣称全流程瓶颈。新sampler47副本仅补指定record_grasp_keyframes_readonly.py白名单，未启动，原sampler／样本／预分析均保留。

GEN47现仅最小Mode副本 `4ecadf299611153f32893c7f0ae009848106d5ab7236975a627790c5dcd47d28`，回执 `verification/gen47_profile_identity_preparation_r1/result.json` SHA `e15b8ee6…`：独立观察直接返回原已绑定prepared，成功mode profile此支明确缺失、原ros_prepare_ms／异常profile保留；普通view_source分支在原bind前完成profile并返回同一bound实例，其他分支保持成功profile。没有写frozen／bound对象字段或放松is门，正常bound成功profile仅是绑定前快照。七GEN47 idle-helper草稿已按GEN46真实部署pins及1050／301／8545历史克隆、静态审无阻断（回执 `67f1385f…`），尚未执行；GEN47新增测试／最终counts、完整回归、部署和新实物仍待后续正式证据，不能沿用GEN46绿结果。三文档先备份读回、仅追加，回执 `maintenance/gen46_actual_failure_gen47_staged_document_checkpoint_1792312538003897870/`，本次文档操作没有改原源码／测试／控制、旧证据或发ROS动作。


## GEN46／GEN47回归清单边界：来源覆盖不等于全部测试执行（2026-10-18 UTC）

本文各代“完整回归通过”均指当代封版的固定任务回归清单已完整执行、用例身份无重复或遗漏，不代表仓库所有测试通过。GEN47基线manifest SHA `90c4b3e42ed37413448ee9fb23304c02a3261b522cdc9ad5f4e61a4182cb555e` 的1050来源中有582个basename为test_*.py的文件；GEN46实际执行清单301文件／8545项是其中子集，另281文件未纳入这次固定清单。独立只读 `verification/gen47_fixed_scope_boundary_review_r1/receipt.json` SHA `4810ed4ff7b99b65d7d6d0968ddd32d9840bb9c3737cc45b9c96f6cd0d47f149`、review.json SHA `4693666c7c4528a8af2c8b5c76eb89ff71c54f0b851892a3f5f2c05d6b3cf752` 列出582来源、301执行及281差集的精确路径／SHA。保存源码、import fixture模块或使用其中helper函数，都不等于该文件的pytest用例已收集／执行；也不能推断281项历史上从未被单独运行。

已证形成机制：冻结GEN43 serial r2在200–220行继承GEN42 baseline.test_scope并追加两份显式new，再把该scope逐项传pytest；后继parallel保留历史XML精确身份，只增显式new／supplement，不自动将source map所有test_*.py加入。可核血缘为GEN40 279／8043→GEN41 282／8168→GEN42 286／8216→GEN43 288／8258→GEN44 290／8289→GEN45 298／8475→GEN46 301／8545。未证明更早279 seed的选择理由，也不为281项猜GUI／硬件等分类、增加豁免或盲目扩跑。

GEN47现明确补四份直接相关旧文件：src/alicia_grasp_modes/tests/下的test_silhouette_observation_view_source.py、test_unknown_observation_view_source.py、test_silhouette_observation_planning.py、test_silhouette_source_runtime.py，均在原1050来源且不在GEN46执行301中，旧字节不改。加一份新身份交接测试后，计划为原301＋4supp＋1new＝306文件、1052来源，case总数以guarded实际收集为准，尚不猜值；helper r2已按suppfiles4／newfiles1记账并用manifest／full／XML实际case合计闭环，不把minimum门或源码数量当测试通过证据。

G46漏检不能仅归咎四文件未入清单：其中旧regular分支已有返回对象／guard检查，未执行是相关缺口；GEN46新增31项profile provider又将independent／unknown分支设False，旧planning fixture为隔离promotion替换bind／require，实际独立Mode prepare→原bind→返回同一prepared→原accept的身份链仍未完整覆盖。新GEN47链需保原guard并验证该真实调用链；其测量／图像／endpoint provider边界和fixture角色仍须明确，不能仅凭测试名称称历史现场重放或实物证明。本次只读范围审查没有运行281或新增豁免。三文档已备份、旧前缀精确保留并读回，回执 `maintenance/gen47_fixed_task_scope_document_clarification_1792313045686876920/`；不改旧回归／失败回执或源码／控制。


## GEN47 身份交接配对与固定8646回归通过，release已封；部署／实物待独立回执（2026-10-18 UTC）

本节补齐前节“GEN47 staged／cases待实收”的当前离线状态，旧G46已封口failure、原红绿回执与范围说明保留。最终实际W候选 `verification/gen47_full_preparation_r1/candidate_manifest.json` SHA `029a99e3514ce8c7df88273a47526345eafbd46280a109d828017d953708caae` 固定1052来源，仅原Mode文件从GEN46 `504d45fc…` 改为 `4ecadf299611153f32893c7f0ae009848106d5ab7236975a627790c5dcd47d28`，新增身份链test `d09f079e…` 和G46 request2小metadata fixture `2c6b3a88…`；1050份基线中其余1049份来源与原301测试字节核验保持。严格 `bound is prepared` 门不改，独立观察支返回helper已绑定的原实例；normal view-source支先profile后原bind、尾部返回同一实例，无frozen字段写入。owner／SDK／生命周期／校准与后续真实路径／运动门保持原契约。

配对专项 `verification/gen47_baseline_focus_r1/result.json` SHA `2c7658e4ab59fe0d57f2ca11d2ad109b5ea005c1202044abc63b527941882a6d` 为101项92P／9F／0E／0skip，候选 `verification/gen47_candidate_focus_r1/result.json` SHA `209b4ef7dd782ee42ef8e6127b33276baf63fe633a29f095a1fba8be4744d298` 为同101身份全P。两边只Mode源不同，T／F／四份旧专项字节、guard与实际import路径／SHA均核验；独立配对审查 `verification/gen47_paired_identity_independent_review_r1/review.json` SHA `0e2029000b2ec84b338fc54749d97fc1c22b9b6af2bd3a88e599fa7cc4bcc387`。旧补充88项是87P1F→88P，新13项是5P8F→13P；9红分别含2个direct require、4个健康身份前提、2个fixture旧profile request77衍生断言与1个旧ordinary原is断言，不能说成9次历史现场错误。新实测独立fixture由原measured preflight生成缺侧trigger／gaps，恢复原capture／bind／require后call-through，确实运行原Mode prepare→bind→return→accept；RGBD／geometry／TF与空endpoint是明示provider，仅到原no-endpoint硬门，不是历史完整图像／MoveIt路径、运动或夹持重放。

固定完整任务清单为原301文件／8545精确用例＋四份原source-view专项22＋12＋14＋40＝88项＋1新文件13项，共306文件／8646项；不是来源表全部test文件或全仓测试。`verification/gen47_full_parallel_r1/result.json` SHA `c27338ca366882112b20da5ba8bd126fda113a7b742d7d0c4626026c52b2f526` 已正式passed：8646P／0F／0E／0skip，1052源、7worker，实测墙时322.301759758秒。原301字节及8545用例身份精确保留，全部用例无重复／遗漏，XML／worker／plan／来源稳定与guard／provenance／owned-PGID退出闭环均通过。独立终验 `verification/gen47_full_parallel_independent_monitor_r1/result.json` SHA `73fe2a7ecdcd980dc9adff04d6d2a86cdf700293cdd7d58295f5d85e063af0d6` 再核七片XML／文件／bootstrap／边界和1052当前字节通过。此为本代固定清单的完整结果，配对101专项本身不替代full，7worker墙时也不是全任务现场性能收益。

正式静态审查 `verification/gen47_independent_release_review_r1/result.json` SHA `5474589c70286f35d0ac767cf0576fb5c3cd4bb4927fcba5e18e9a8742a77bfa` 绑定最终1052源与Mode／T／F／runner／七helper共11文件，无阻断；其 `full_regression_passed=false` 是回归尚运行时的静态快照，不改写原件。release `verification/gen47_release_manifest.json` SHA `69e63cc71c4c63f1bbeaa2693dd88829363f06c878117f5f6129f38eaaf43e5a` 已封，installed表示项目源已安装并验明；封口快照仍为 `runtime_deployed=false`／`physical_grasp_verified=false`。root开始R47空闲预检，本检查点尚未引用GEN47运行部署／最终化回执，也没有新的真实抓取或实物成功证据；不得将sealed或离线接纳门通过写成任务已抓取成功。

profiling缺口需保留：独立观察成功返回原已bound prepared，新增 `request_preparation_profile` 明确缺失／None，原 `ros_prepare_ms` 仍保留，prepare异常的request-bound profile仍可保留；这不是该成功支各细阶段完整可观测。normal有view-source的成功profile在原bind前取快照，后续bind／lifecycle尾段不是完整计时；无view-source的normal成功profile路径保持。原G45具体throwing contract／现场callback顺序仍未定位，GEN47未实施fresh bridge，也未证明G45原失效已修复；G46“未Task／无运动”历史failure及下一真实任务按实际时间戳分段、recorder覆盖与新鲜场景／SDK／完整路径验收要求继续保持。

本次仅追加三文档，先保存原字节小备份并读回，旧全文前缀精确保留；回执 `maintenance/gen47_full_sealed_document_checkpoint_1792313709189090681/`。1052封版源、runner／helper／测试、持续授权和控制未改，未另启测试、加载、采样、ROS／运动／温度／上传或清理。


## G47观察后未产出接触方案；GEN48保守可见性家族修复固定8662项全过（2026-10-18 UTC）

本节补齐前一GEN47 sealed检查点后的实际结果。GEN47运行部署 gen47_runtime/gen47_runtime_deployment.json SHA `6e41bb2528b44adbbe6409fcae6c1a8f61099ffc0df78b454b37d9ac16b2a637`、最终化 deployment_finalization.json SHA `52cd91534510aa475964a65033fb8d630712e6da343e3d12634a59da118d0d45` 已通过，4消费者刷新、7硬件／相机／GUI节点保留。真实新任务 grasp_records/20261018T085552.871836Z_7d7d31b2570b433b8ee05398edc47d73/ 为selection7／observe_return、target epoch4／g1-t4，已closed failure；原GEN46 prepared身份错误已跨过，不能用原ACCEPT_FAILED解释此轮。初始独立观察计划 d488a32a969d4cb076975ac1 已接纳，实际提交轨迹时长30.604秒、time_scale1.0，轨迹SHA `33c71372dcdc3f472177718f565eae6363534f8b9429a0eab7c39a4c74527839`；该数是控制器提交时长，不是独立测得的精确物理运动耗时。

第一处未完成交接在补视后request16几何／候选到接触方案：到位稳定、同目标测量配准和三帧融合已完成，最终source1792313803719039440，三源1792313803191381216／1792313803454153060／1792313803719039440。station盒顶mask10945/10996＝99.5362%、整盒11743/12068＝97.3069%、RGB最大残差2.2467605像素均满足原门；盒形仍被common cuboid family的top/support silhouette visibility稳定性门拒绝。相机投影距负x面仅约0.100毫米，原可行家族确实跨过该可见性边界；不是图像不清楚或mask不足，也未证明现场物体变化。初始视角另有RGB残差4.66379像素和实测负侧共同接触高度不足，不能将两视角的失败门混同。

station tabletop30提案中22条超过原25毫米reach预算，其余8条接触物化未通过、材料化0；learned12条首拒为6stage倾角、2bilateral、4collision。主funnel的6＋3＋4多一项是额外计入tabletop源摘要，不是13条learned。5个adaptive profiles实际存在，GRASPNET_STAGE_PROFILE_UNAVAILABLE是候选拒因Counter众数，不表示配置或性能profile缺失。Task于1792313807.093189以NEAR_FIELD_SURFACE_VIEW_REQUIRED失败，producer firstloss在1792313807.100857随后发生，不能倒因为真实目标丢失。未接纳接触计划，未进入GEN45零步、stage0 current CAD、held approach、下降、stage2或闭爪；本轮只有观察运动。最终 verification/gen47_actual_handoff_monitor_r1/result.json SHA `7ff0fe4a27fc37e05945159acafc391192683c490a5d08a120f27758e61527dd`、first_handoff_cause.json SHA `50d973d321b1fa3d6f514669051a4d3b6c5e908311bb8de3c894b7dea2bc283b` 保持failure。root已按 gen47_runtime/after_attempt_manual_r1/result.json SHA `2b8c83cb725f02fa305ee68e56abaff81ad3dd245989bc8b2be0c0352da1505e` 恢复manual generation7／inactive。

GEN48先使用封口原记录重现原门。verification/gen48_g47_exact_box_visibility_probe_r1/result.json SHA `272a4b842e6dde637f2d737b3a042fba615e2e3c80746722f8faab56647f48f1` 绑定3帧原RGB／depth／mask、已录相机参数、原audit和trace，原资格仍false；final原图 attempt_r6/request16_final_original_color.png SHA `f8dcb3e6899a4ceb34561dc8dde1b036f4be5c8cf6895996cd786afe126404fb` 未缩放或标绘。重算audit有21个浮点尾差、最大5.233e-13像素，严格相等红项及早期helper失败保留，不冒称逐位audit相等；像素SHA、失败code、source身份和整数计数精确一致。CameraInfo未录制，标定来自已录参数，不能称曝光同步消息。

候选唯一生产修改cuboid_rgb_interval.py，SHA `f724adea2782b414cccac9154bbd8166ffd498e6f3d4742a68712aa62835ade5`：临界面显式保留top／support两种物理解释，用四条原RGB raster strips、原像素／高度误差计算可见性家族，并由同一RegularBox axis／yaw／height保守包络交给既有开口、完整点包络、CAD和路径检查。9个物理分支仅以全角度必要区间符号矛盾排除7个、保留2个；不以单theta0或启发joint失败判空。原axis最低预算1.7893575／2.2421399毫米、yaw floor和height单调闭包保留，未知射线、外圈、精度、来源和JSON消费者重验不降；旧audit仍走legacy检查，不造实测侧面点。16-assignment诊断 verification/gen48_assignment_alternative_projection_r1/result.json SHA `79c0e485fba750ad907d777a6675f1e5f51681bbd65d7cb8c4eb6f462513c7a9`、独立数学review gen48_visibility_family_independent_review_r1/review.json SHA `437bd6e8e81c5d991aea5189c44ffc7b9f84dc2c168fe8247094b0632142472a`、integration／floor补审 gen48_visibility_family_integration_review_r2/review.json SHA `92298990c8472aa2d047b09b932832ca04e97c7a7e645fb31e92917d4b192d27` 保存推导与有限采样边界。旧50e00a5b…源已冻结于项目 .runtime/gen48_baseline_source/，不可在安装后用W当前文件冒作旧源读回。

同一G47原像素／已接纳replay几何经原qualifier得到REGULAR_BOX_INFERENCE_QUALIFIED，证据 verification/gen48_g47_candidate_qualification_r1/result.json SHA `03b6c0ed6b37b2c6292aa96f18006877cef0529ac2693fde09df258f21579b1c`；仅证明原资格恢复，不是完整prepare或路径／执行接纳。pure proposal追加 gen48_g47_candidate_proposals_r2/result.json SHA `810ee1731cf240d0f6792eb6fee40ba56f8af78ae7b72c61151518df14c486d1` 保留2420实测点及全family包络后产1条提案，需求开口45.928773／50毫米、余量4.071227毫米。配置来自GEN47冻结YAML加已录override，无完整历史remote参数dump；未重放tabletop materializer、endpoint gate、Task或轨迹，不称executor accepted或已有完整可行路径。

固定完整清单为原306文件／8646精确用例＋1新文件16项，共307文件／8662项、1053来源；旧测试字节不改，不等于全仓所有测试。verification/gen48_full_parallel_r1/result.json SHA `6d070c39bd8eb040e9251daadd77c67cf8be3be7bb2188dcbf48653d4dfc4c14` 真全过8662P／0F／0E／0skip，7worker墙时368.165741663秒（6分8.17秒），唯一生产差异50e00a5b…→f724adea…。独立终验 gen48_full_parallel_independent_monitor_r1/completed_full_reconciliation.json SHA `1a476a12ea11a01b87964358766c11c710104de425e12cce33f511a55d41354b` 重核8662 XML身份与plan／七片worker相等、307文件计数、1053源SHA、实际生产import、guard0／foreign0及已知PGID无残留。release verification/gen48_release_manifest.json SHA `72e26040a4052e3e49ee129a8b3a9de04af43947603fede05e0fa40992904de7` 已正式封；本检查点root正在GEN48只读部署预检，尚未引用GEN48 reload／finalizer／新实物回执，封口runtime_deployed=false／physical_grasp_verified=false保持。

性能证据分开解释。GEN48 full当窗2×约3秒实际7pytest占684.31%／704.32%单核CPU，RSS合计约2.219／2.205GB，系统IOwait0%／0.221%，gen48_full_parallel_independent_monitor_r1/resource_windows.json SHA `b70dbffa37fab8e0c6ed27f54306654ea4e2be0d6e4c0cf170a5c3648cdd9d7c`；只支持两个离线测试窗口约7核并行、当窗未呈现SanStand IO堵塞，不能外推整轮或实物任务。G47实物资源另见 verification/gen47_actual_task_resources_r1/analysis_r1.json SHA `819d7c6940c257448b23c76714baa27fbc636da34d2885c7893e6f72a208b0cb`：153点，station仅4行／3间隔3.139秒，系统12核忙39.35%、IOwait0.078%；request16 geometry1.81169／base2.68199秒＝67.55%，请求端到端2.96052秒。scope重叠时间不相加，wall减thread CPU不证明锁或网络因果。旧sampler漏记recorder，CPU／RSS／IO是未知而非零；下一实际GEN48拟用修订sampler补测。

本次三文档先无损备份读回，仅追加当前事实；旧G43–G47 failure、红项、部分回放与未解决G45原throwing contract保留。最新用户已恢复处理，active52由root管理；文档操作不改1053封版源／测试／helper／控制，不查询温度、不触ROS／硬件、不上传或清理。新资格、pure提案和离线full不等于实物抓取成功。



## GEN48实物结果与GEN49交接首因：完整失败仍须如实保留（2026-10-18 UTC）

GEN48实际加载已经完成，gen48_runtime/gen48_runtime_deployment.json SHA ac8e62dff7871105e436621b196ac4322290bc9641a33027945fec8385e73601 补齐前节部署待证；封版release原字节不改。G48记录 grasp_records/20261018T095014.238124Z_ea3e1758e151468c9c945b7e94a07b1d 已关闭为failure，未接纳CONTACT、未到预抓取下降或闭爪。初始观察计划1210e81d2b40c8de6a7a2df1、selection8；观察轨迹26.411秒并到位qualified。request22三源1792317082624930858/1792317083490865230/1792317083889718770，经原硬门后19条接触候选全部被终点左右手指与必要目标包络碰撞拒绝。原atomic audit verification/gen48_actual_handoff_monitor_r1/request22_atomic_audit_e7886527.json SHA e788652700db6369e882e4bf93d35191fff4d04fdeaa4d4785677359e59a8438，不能把历史失败或GEN48离线通过改写为实物成功。

本轮盒形仍未取得资格，内部原因为unknown mask band lies outside complete cuboid uncertainty family。精确RGB/depth/mask回放 verification/gen49_g48_exact_box_unknown_probe_r1/result.json SHA b6f7657331b0e35ad87f2c421e761c4060a10599581cb57eafaa2fd7241fc50c：3994个未知深度像素中11个未满足完整像素单元判定；6个中心射线命中、5个中心未命中，其中1个连五条射线都未命中。因此仅把四角AND改成中心或OR仍不能解决当前帧，不能随意删点或加阈值。原RGB边缘误差2.42056像素、盒顶覆盖0.9960113不等于完整未知带已合格。回放计数/坐标/原因相同，浮点细节最大1.258e-12差异，不称bit-exact。fallback包络投影到首候选夹取轴约66.731毫米，融合点约62.499毫米；不据此把包络当成物体实际窄边宽度，也不关闭碰撞门。静态复核 verification/gen49_g48_fallback_collision_review_r1/review.json SHA 845786a6744454280987e3c831cc432ebe26da5626ab72c2e9603558c9a6da86。

另一个独立首断点已经在原Task回调复现：规划终态NEAR_FIELD_NO_REACHABLE_CANDIDATE消息在1792317106945835351到达，256203890ns后被clock-only preview覆盖；原等待逻辑在读取普通终态前先返回metric pending，最终等到原phase deadline才报TARGET_LOST。verification/gen49_g48_terminal_baseline_r3/result.json SHA de6cb52deb62697660a391bf55d1def23e2b494a91d599b3d588491de3d99c39 保存实际序列化wire和原callback反事实回放；SDK是显式固定站位provider，不声称重建历史线程锁调度或真实目标丢失。GEN49正在副本中补同任务、站位和三源归属的已完成失败收据，使其独立于临时预览保存，旧回调不得覆盖新有效计划。此检查点尚未完成GEN49完整回归、安装或部署；不延长原deadline，不增加执行权限或修改几何门。

实际任务资源分析 verification/gen49_g48_actual_resources_r2/result.json SHA 7420701daa52d24f350a060296d293f2748351de49337d157ff2747811a20f63，独立复核3bd6326416f4ef786250d9d32386168a3df0168f0c1f0edc8db679375153a0fc：站位到规划完成的25.285秒覆盖窗，12核系统忙44.97%、IOwait1.08%，unknown约99.47%、remote95.00%单核；完成结果到任务失败覆盖63.158秒，IOwait1.18%，remote降至21.80%。前者是实际多进程任务负载，后者表明应区分等待与计算；不能仅据此归因锁/队列/设备时延。recorder已纳入PID/start计数，单样本窗口CPU保留unknown而非0。没有为了提速写系统盘或以占满核心为目标。

用户暂停后再次明确继续处理，当前control active54，运行仍为GEN48、manual idle，未在GEN49修复阶段启动新动作。暂停后机械臂姿态已改变；后续实物必须重新采集测量/画面并验证路径，不复用G48旧站位或旧失败计划。用户新的现场答复“已停止调整，双手及前臂已移开”保存在gen49_resume_r1/hands_reply_3c947f04.json；它不是未来图像的新鲜性凭证。所有旧红项、原结果和当前必要数据保留，未上传或清理。


## GEN49完整回归、实物首断点与到位后微动核查（2026-10-18 UTC）

GEN49已完成固定任务范围完整回归：1056份源文件、309份测试文件、8747例，全部通过，无失败/错误/跳过；7个worker，300.518588秒。正式结果 verification/gen49_full_parallel_r1/result.json SHA e3b191c4c1d9926fb850f82df8a0478d6493cdc4e3d39eec741998f55e42e90e；release SHA c5dea17d0ee7e29b5bd1f8833eb670c86dbe3a80498f05a162d0bf884f607825。空闲加载完成，gen49_runtime/gen49_runtime_deployment.json SHA 2b09e551d1f2faa4d9b9522812345d33aeeaed00683a1d9e18508f4959d29588。只修完整接触搜索失败的归属与保存，未改7毫米支持面差值门、8秒等待或碰撞/夹爪限制。实际加载与离线通过均不等于实物成功。

实物记录 grasp_records/20261018T110845.987064Z_143620cd21094235a5ac9166e012ca87 已封口，结果failure；一次观察运动结束、三源双ACK成功，随后在camera-range检查、尚未接触规划时失败。末合格源1792321796341869592的支持差值6.6085619364毫米；新源1792321796686522722在20.252毫秒处理后报7.165毫米大于原7毫米，生成target_lost锁存。其后48条status中7条新源报告支持矛盾、41条target_lost_requires_new_generation，没有READY。盒子在原图仍清晰可见。Task又设了比这三帧更晚的range cutoff，且该wait未消费已明确的支持/目标失效原因，8秒后才报通用OBSERVATION_CAMERA_RANGE_TIMEOUT；cutoff不是唯一根因，更晚真实矛盾不能被旧合格帧覆盖。首因回执 verification/gen49_actual_handoff_monitor_r1/final_review.json SHA d93511656fa0ab92b79aec815002a82919bf41c7109d34e0f1e7e23445596578。未生成/接纳CONTACT、未下降/闭爪，GEN49终态交接本轮尚未在实物走到。

用户提出“可能还在到预观察位途中、未停稳就测量”。原包核对625份SDK 06/00位置与625份accepted逐条相等；主action于1792321794758522324成功结束，三图分别晚1.26035/1.45007/1.58335秒。Task另有9个独立样本、0.800025714秒、六轴范围为0的真实稳定窗。然而第2关节在1792321796014351599至1792321796114392082之间又变化2个编码计数，约0.176度；首图1792321796018874883夹在这两个反馈之间。后两图和首支持失败图两侧六轴反馈均一致。因此既不能说主运动仍未结束，也不能说整个采集阶段完全无微动。原停稳门0.0025弧度与采集源资格0.004弧度用途不同，尚未改变。反馈戳为host解析、图像戳为host读完，曝光时钟未标定；控制器速度0不是独立实测速度，不能据其排除末端/相机余振。verification/gen49_arrival_motion_audit_r1/analysis_r1.json SHA 41fe7f171a9d5720bd25d636a474801c8074aec5ce468b2589403aa918f39121 保存精确时间及证据。

五张原RGB离线位移诊断 verification/gen49_arrival_pixel_motion_r1/result.json SHA 88d2f630281bbfb65a34b1aacc3f878ac73d3e6d123887074874a58a85fce97f：末合格至首失败的0.34465313秒内，桌面特征位移模中位0.509像素、盒区域0.190像素，均只属图像变化证据；不将亚像素变化认定为7毫米差异的原因或物理无振动证明。前两张qualified RGB在标准/supervisor图像topic未录到。随后跨topic定向核对发现，第二张源1792321796208590507的RGBD在/experiment/observation_rgbd中保存；第一张源1792321796018874883在这两类topic均未找到。此处纠正先前将单topic缺失概括为整个bag缺失的说法，证据 verification/gen50_g49_reference_source_availability_r1/result.json SHA 8ba5c3aeec73bf6e131ae319dba43719ee2fdb3a9ff171565c835fea553c70f4；不虚构缺失图像。

实际资源采样 verification/gen49_actual_task_resources_r1/analysis_r1.json SHA 49200b2d1a5c5f96d7aa262d76351709d4bcb303fa5fc47674269d6f224f324f：184样本中44样本覆盖44.656秒Task-active，开始晚于运动阶段14.006秒；其余140样本为失败后空闲，不并入任务负载。active覆盖窗12核忙14.76%、IOwait1.66%，range窗7.257秒忙20.03%、IOwait5.35%。首矛盾本身仅20.252毫秒，不是计算占用8秒，也不能凭采样把失败归因SanStand。

本次失败后已恢复手动、确认任务不活动：gen49_runtime/after_attempt_manual_r1/result.json SHA 651befcdbe096a20c8eecfb1cebdc81bebdb997ff936abb8ca0764a4044184de。持续授权仍active revision54，用户未要求暂停；后续在离线分析到位稳定契约、合格三源交接和支持面失效恢复，不自动复跑旧运动。尚未制作/部署GEN50生产修改，7毫米和8秒未变，旧实物失败不改记成功。


## GEN50 到位后采集连续停稳修复：专项验证阶段（2026-10-18 UTC）

用户提出“还在运动或未完全停稳就测量”。原 G49 主轨迹已有成功回执；原判稳窗 0.800025714 秒内 9 个 SDK 实测反馈六关节峰峰值为零，但之后 J2 反馈改变 2 个编码计数、约 0.176°，第一张确认图像时间夹在变化前后两个反馈之间。主运动已结束和采集全过程稳定不能混为一谈。图像时间为主机接收相关时钟，不能据此证明实际曝光瞬间或排除机械振动。

修复沿用任务实际停稳参数（本次 0.8 秒、0.0025 rad、最少 3 个独立源），将其贯穿三帧确认及发布提交；未提交的微动只清本次确认、原位有界重采，保持目标/阶段/到位时间和原 3 秒期限。原 0.004 rad 身份变化约束及 7 mm 支持面偏差检查保持。完成回执冻结；迟到的原窗口反证不得被丢弃或覆盖成新回执。

按原 42 条 SDK 反馈和原帧顺序回放，旧三确认帧及首个支持异常帧跨越微动，均不满足连续停稳窗；首个重新满足完整停稳窗的原 SDK 时刻为 1792321796914409712，首可用原图源为 1792321797021150112。保留中间 1792321797353924036 的 7.257 mm 支持异常，不能挑掉坏帧拼凑成功。后续三帧有符合原支持/外观条件的材料，但未证明原 G49 三帧确认、接触规划或实物成功。晚于主轨迹成功约 9 秒仍有支持异常，故停稳修复不是全部失败原因已解决的证明。

专项过程：原 231 项运行中 230 过、1 个新增测试因直接处理图像而遗漏正常接收入口，触发原图像过期检查；修正仅限新测试。之后 31 个行为全过，但审计漏记动态感知模块，正式结果仍保留为未通过；只扩展新验证器的真实模块来源采集，原隔离/来源要求不变。最终 31 项正式通过，已通过的 200 项旧流程/端到端结果保留。固定完整范围为历史 8747 + 40 个未纳入旧范围的既有测试 + 31 个新增测试 = 8818，312 个测试文件，尚未完成本代完整回归、部署或实物验证。

证据位于 verification/gen50_original_failure_policy_review_r1、gen50_g49_appearance_material_probe_r1、gen50_focus_r1/r2/r3、gen50_collected_candidate_r3；精确路径与 SHA 保存在本次外盘 maintenance 检查点。


## GEN50 完整回归、加载与一次补视实测结果（2026-10-18 UTC）

安装后的 1058 份冻结源码完成 312 文件、8818 项固定范围回归，全部通过，7 个 worker，实测 329.183 秒；该范围是历史 8747 + 40 项既有补充 + 31 项新增，不宣称覆盖仓库任意未纳入测试。两个 3 秒真实回归窗口 CPU 合计约 685.77%/706.12%，RSS 约 2.27/2.26 GB，系统 iowait 0.195%/0%；不能把短窗外推为整场实物任务性能。完整回归无重复/遗漏身份、来源漂移、外部调用或残留测试进程组。

已加载 GEN50 三计算节点及运动网关，保留七个硬件/GUI进程。网关的 observation compensation 实际路径会延迟导入本代测量模块，故也需要更新。驱动/相机/上位机未因此重启，温度查询和关节失能均未执行。发布清单 verification/gen50_release_manifest.json，部署 gen50_runtime/gen50_runtime_deployment.json。

实物记录 `grasp_records/20261018T121732.849491Z_2ed8c857049d4bfebf3cfcc9f496ec7b`：新画面最初见双手，未启动；收到实际回复 call_5c0a6509fee24a2da87724a4cdc6c0dc“已停止调整，双手及前臂已移开”后，重采新画面并核连续20个SDK样本 delta=0，按持续授权启动 selection10/observe_return，未复用旧计划。初始接触方案未合格，完成一次观察运动。

已实测打通本次交接：1792325910.515979 判稳（9 个独立accepted反馈，约0.88秒等待；原测量窗1792325909687068642–1792325910487090626峰峰值0），请求携带原 .8s/.0025rad/min3 策略；三源1792325910711945533、1792325910911678791、1792325911115216970获unknown/remote双ACK，qualified完成；5911.412827进入距离检查，5911.819409进入near-field接触规划。此轮证明正常稳定采集与后续range交接通过，未证明真实现场触发过微动后的重采。

后续仍失败，未接近、下降或闭爪：截至封口有14次已完成strict预检调用，其中8次predicted_command手指/目标OBB碰撞、1次nominal手指/目标OBB碰撞、4次PREGRASP_HELD_AXES_GUIDE_DOES_NOT_REACH_FIXED_GOAL、1次原near-field截止期检查拒绝；这是调用统计，不冒充全部候选生成数或全量枚举完成。Task于1792326000.213945以NEAR_FIELD_DIRECT_TIMEOUT失败，6000.226380释放执行槽；6000.279141的目标丢失发生在失败之后，不能倒置成此次根因。录制正常关闭、结果failure，不能记为成功。

已核上位机自身latched true确认手动、selection10任务inactive，未修改active/revision54持续授权；当前无自动运动。下一步未完成项：用本次已保存strict路径诊断逐项区分名义路径碰撞、预测跟随路径碰撞和固定预抓取目标不可达，定位首个无法产出可执行接触计划的环节。不能仅加长等待、放宽碰撞或将后续TARGET_LOST当首因。


GEN50 实际任务资源补充：只计本次采样中完整位于近场等待/预检阶段的56.724秒，11个部署节点合计平均约3.60核，整机busy39.02%、iowait0.986%，最低可用内存8.34 GiB；未见全机CPU/内存/IO饱和，不能把此次规划到期归因于SanStand写入或核心总数不足。unknown/gateway/Task平均分别约95.44%/70.11%/57.03%单核CPU，节点阶段开销仍可进一步剖析；观察运动和早期准备未被本窗口覆盖。终态后的idle样本单列，未用于稀释任务均值；外盘写入为整盘统计，未冒称完整录制进程归因。证据 `verification/gen50_actual_task_resource_r1/analysis.json`（SHA b02f1c97d7566961c971fbc8e02387ffd5f63f75b6d0dbd5f9fc78f54940e76b）。


## GEN50 用户重新对准后的第二轮实测（2026-10-18 UTC）

用户要求重新对准后再试一轮，若同类失败则优化算法。启动新画面左侧见手指，未运动；收到 call_7f66f4fa5d474677ade33bce98350583“已停止调整，双手及前臂已移开”后重采画面，连续20条SDK反馈无变化，1058份发布源码一致，沿用已通过的8818项回归，没有无故重跑。新记录 `grasp_records/20261018T123624.045793Z_1db3d3bb4c554d7590c8c8003c414fb5`，selection11/observe_return。

完成一次真实观察运动；7026.723156判稳约0.88秒、9条独立accepted反馈span0。三源1792327026858420848/1792327027058121204/1792327027257877588完成双节点确认，7027.516895 qualified，7028.134490进入近场候选等待。此轮未触发微动重采，不能作为该分支实物证明。

首个失败不同于上一轮：R30/source1792327029323935508、内部generation15/targetepoch8，盒形推断实际运行且原像素/目标绑定有效，但BOX_INFERENCE_PRECISION_VIEW_REQUIRED；cuboid完整轮廓/角臂最大偏差3.231948px超过原sqrt(8)px，outer分支也未形成合格共同解释。退回实测面后tabletop候选materialized=0，12条learned候选locallyvalid=0。Task在1792327034.409284以NEAR_FIELD_SURFACE_VIEW_REQUIRED结束，本轮完成strict服务0次，不是上轮strict14次后共享期限耗尽。各拒绝计数来自不同阶段可能重叠，不简单相加成独立候选总数。

未接近、下降、闭爪或抓取成功。录制failure且正常关闭，wrapper退出6、recorder退出0；已得到上位机自身手动确认和selection11 inactive。持续授权active/revision54未撤销，无第二次自动启动。原始R30 RGB提取与audit色彩数组SHA9592ef20b7cfca3f8882220e14740c302d4216bdb952cb03754ad6e473c809e6完全匹配，供离线分析，不产生新鲜执行权限。

当前离线工作：比较盒形拟合目标和最终轮廓验收、原始与融合几何的影响，以及这次相邻已采源的可用性。尚未据此修改生产代码、放宽碰撞/开口或宣称已修复。旧轮固定guide拒绝仅证明有界guide未达到固定目标，不能称全局不可达。完整两轮对比 `verification/gen50_retry_actual_handoff_r1/final_comparison.json`，当前状态 `gen50_runtime/retry_after_attempt_progress_r1.json`。


## GEN51：用户指定四像素轮廓容差与共享预抓取修正（2026-10-18 UTC）

用户明确将盒形完整轮廓偏差上限从sqrt(8)（约2.83像素）改为4.0像素。outer_rgb_rectangle与cuboid_rgb_interval的生成和下游复核统一使用RGB_CONTOUR_MAX_DISTANCE_PX=4.0；原2像素实测边响应采样带、尺寸/高度/偏航误差预算、真实来源、开口和碰撞检查保持。不新增101射线硬门，未部署离线试验的minimax拟合。

原R30/source1792327029323935508正式环境回放保留原RGBD/mask/TF/融合几何，3.231948341936079像素已越过新轮廓门，计算约1.776秒；随后原BOX_MEASURED_GEOMETRY_CONFLICT仍拒绝。point956/axis0超出完整family包络1.215624075毫米，超过原1毫米门。没有qualified model，不能声称开口/执行候选通过。实际350个Canny对应像素单元及切向残差被现有family覆盖，未重复增加误差预算；不推广为任意4像素扰动的保证。证据verification/gen51_retry_tabletop_review_r1/review_result.json，SHA21a76180330966b270ca2a2299d50e22c85628cfd46584ec4a07a017b28b8506。

point956原集合digest及逐float归属已核：联合数组前790点是当前raw且无此点；它等于原fused.points_base[171]，view_sources=[0]，历史源1792326986987499713，比R30末帧早42.336435795秒。不是OBB虚拟角点。只能证明已注册历史测量来源，不能据此认定配准错误或删除点。证据verification/gen51_r30_point956_origin_review_r1/result_r2.json，SHAac923542c7731fb0c167fc26f722aa8b8537aa0be7b2dd8cd14d20a435d6be86。

同时完成原G50固定guide失败的有界搜索补充：旧搜索未达到原位置容差时，在相同剩余整数SDK预算内补一次归一化优化及最多81个量化邻点；预测与feedforward共享。4条原失败记录在原固定目标容差内通过条件端点预测，proposal计数一致。原9条碰撞已由原FK/SAT重现，继续拒绝。条件端点通过不等于完整路径或物理成功；原held轴、计数、跟随误差、期限、控制权、新鲜反馈、路径及运动后响应检查保持。

366项专项/15文件全部通过，20.429秒。安装后8944项完整回归/317文件/1061份来源全部通过，7worker、325.668秒，无失败/错误/跳过、遗漏/重复、外部边界调用或混入源码。保留原8818项，加24项新增与102项既有补充覆盖，旧测试字节未改。两段4秒采样约7.04/6.95核，内存1.74/2.26GiB，系统iowait1.29%/0.17%，不是全程平均。完整结果SHA0fe40215cbb85978cda7fc9c18c0c37d10203fd9ccfcc7e173252fa6f81cf0c6；发布SHA1effd4af6cdcc2676d669c37b7d77ce0decb2244d61c44a8e60ac14599788083。

已在selection11、原epoch1792286012067798399、手动且任务/动作空闲时加载Task、remote、unknown与原父进程管理的gateway，保留7个硬件/相机/GUI进程。双reset ACK、新鲜SDK、source/参数/PID及最终manual/inactive核对通过；active/revision54持续授权未变，当前指针已指GEN51。部署SHAc7da910b1fa77108735f5a340ba616d12fc6c66487bb62a0572a3776e1141aba。本次无新抓取、下降闭爪、温度查询或关节失能。未完成项：历史融合点与当前模型的一致性，以及接触路径实物验证；软件通过不记为实物成功。


## GEN51 用户重新对准后的实测（2026-10-18 06:25–06:27 PDT）

用户要求“已经对准了目标物，进行抓取任务”。初帧左上肢体经call_1c1b95c8c8ee41629be7ca6824105722明确为腿部、双手及前臂已移开；重采grasp_fresh_scene_r2无手。20条SDK反馈delta0，部署1061份source与8944项已通过版本一致，无重复回归。记录grasp_records/20261018T132526.747381Z_787872d637b749b29ea988feb844e2e8，selection12，observe_return。

一次观察运动完成，9987.213897判稳，0.83秒/9条独立SDK反馈span0。三源1792329987540141582、1792329987869803190、1792329988144359350获得双节点确认；9988.534864 qualified，9989.016279进入近场接触规划等待。没有再次补视或下降闭爪。

首strict plan336653…真实使用schema3 regular_box_model_inference，完整资格maximum_observed_model_excess=0.388206毫米；完整RGB最大2.723319945像素、corner最大1.56027像素。此帧小于旧sqrt8阈值，所以不能称实物已验证3–4像素新增余量，但确已生成合格盒形并交给strict。原证据verification/gen51_actual_handoff_monitor_r1/first_strict_contact_evidence_original_decoded.json（SHA14c475b6bb78ebd9263b148de5c94a2d68bb3bd5e9fa28a54f6420a96aa3be45）。已确认至少两次strict拒绝来自predicted_command手指/目标OBB在12-end和13-end碰撞。

首Task失败1792330055.168096：TARGET_LOST: station_compute_wait_expired_or_future；0055.175019释放slot，比本轮记录nearfielddeadline1792330076.532452早约21.364秒。该字符串来自站位计算等待契约检查，不能单凭末尾错误断言物体实际离开视野，不能冒称nearfield总预算用尽。源码有source+5秒/会话期限/phase期限的独立上界，具体被验contract及未续期原因仍待核。候选被拒与最终状态失效分别保留，不把单个候选失败当整轮终态。

wrapper退出6、recorder退出0，manifest完整封口为failure。已获得GUI自身latched true并核任务inactive，手动恢复receipt SHA1977ad3dd66ddc6684cd2cf276ec30b62efad6383879cf619e321b6ef1b3190c；没有CONTACT接纳、接近下降或闭爪成功。进度gen51_runtime/after_attempt_progress_r1.json，持续授权active54不变，无自动重试。只读资源采样在首失败前近场64.578秒内：11部署节点约4.143核，system busy46.25%、iowait0.633%，最低可用内存8.306GiB；不归因于外盘写入或全部核心耗尽，不冒充全任务平均。证据verification/gen51_actual_task_resources_r1/nearfield_analysis.json。

GEN51本轮封口补充：最终是3次已完成strict OBB碰撞拒绝，加1次Task失败时仍在途、1792330057.905864晚返回的cancel；不是4次完整碰撞评估。final_review SHAec643a6b6930519fab2a3e3fd3f0374b8917edeae0a3cd437d61c177ed86b6aa。期限源码核查SHA146c5e95a235eca1b96f9a70f756a9e7af60d97c9468ac44a31a4ada12098cbf：相同reason可从本地current record或nested parent验证传播，尚不能锁定哪个实际合同最先到期；没有宣称60秒错误清空、旧GEN45同因或实际目标消失。


## GEN52 原始消息回放及组合修复验证（2026-10-18 UTC）

用户要求继续处理直到实物抓取成功。G51 原始154组 READY/目标/mask均有同源完整消息，保存的零额外处理延迟回放中旧版也能更新至最新合同；因此尚不能声称已重现历史现场的准确Task合同或确定实际消息延迟。对原消息施加明确标记的延迟、乱序和重复，并模拟逐次上下文检查成本后，旧版反复处理过期缓存使新数据失效；新版先执行原合同年龄检查，避免过期数据进入昂贵实时上下文检查。最终新鲜性、控制权、SDK状态及支持面门仍保留，真实控制epoch撤销仍会结束等待。原始与反事实实验分开保存于verification/gen52_station_expiry_evidence_r1。

加入有界Task交接诊断，保留当前合同、拒绝原因和首次/末次事件，诊断异常不影响原失效处理。接触路径采用必要条件早拒：终点已与目标包络碰撞时，经过原时间参数化、路径几何一致性和重定时终点复验后保存原格式失败路径；未命中时仍执行原完整双曲线连续碰撞与机器人检查。没有将条件预测实际路径单独通过当成执行许可，也未删除命令曲线检查。原三条命令曲线碰撞仍拒绝；条件实际曲线虽通过，末端一SDK计数残差角点存在碰撞反例，不能据此直接下降。

组合r1有3项失败，完整保留：两项因隔离工作区缺少历史GEN37 AST比较源码，一项早拒记录未经过原时间参数化导致seq0与原seq22审计要求不一致。新增runner明确校验两份历史比较文件的固定SHA，未替换生产导入；r3早拒补回原时间参数化及原路径一致性检查，旧测试字节未改。最终组合r2的13文件326项全部通过，12.829秒，7worker，来源1065份均未漂移；结果SHA aeca970017db1b5767a3170d72bef0510107ab6e753cfe462923aa81c7e229cf。固定完整范围为原8944+新增23=8967项、320测试文件。此时完整回归/新版加载/实物抓取尚未完成，软件验证不记为实物成功。


## GEN52 完整回归、部署及实物首个拒绝点（2026-10-18 07:34 PDT）

安装后的1065份源码完成320文件8967项完整回归，全部通过，7worker、353.583545秒，无失败/错误/跳过、来源漂移、外部边界调用或残留进程。结果SHA a3cf8d431caa7c932aad44e4dd367b02537398352387100efe55bd7ab1d5b5e4；release SHA dfa045bdf7051cf177e59722ed5ad5b81e856a59e5492d49bc78c2d7a9a367c1。idle loader/finalizer通过，4计算/网关更新、7硬件及GUI进程保留。短3.055秒测试及子进程采样约6.606核、2.626GiB，iowait0；先前只采wrapper的0核窗口不代表实际测试负载。

新图目标清晰、未见手/前臂，沿用用户关于左侧肢体为腿部的实际回复，20条SDK反馈delta0。启动selection13/observe_return；记录grasp_records/20261018T143337.794533Z_bfea8721dba04526980035ef69ebe860。观察轨迹执行，末端无需另行补偿；到位后9条SDK的0.800000488秒窗六轴span0，三新源4064224524497/4064424776792/4064624887704（均带前缀179233）获得双节点确认。

request18/internalgeneration7/targetepoch4/source1792334066357594251的首生产失败为BOX_MEASURED_GEOMETRY_CONFLICT，当前盒形55.871×38.130×19.593毫米，完整RGB最大2.879687像素，已通过用户4像素判据；联合2425点中point1056在长轴超完整误差family3.182664492毫米，允许1毫米。精确来源为融合snapshot[257]、原初视角view0/source1792334020688617944，不在806个当前raw点中。原注册参考与snapshot点经原T逆变换逐值一致，模型/点同时变换后也复现同超界；未发现漏/重复变换，尚不能证明原ICP或该历史深度物理正确，不删点/不改门。原ICP与identity两个注册解释均不满足当前完整盒形。

tabletop32 proposals、materialized0，learned12局部候选中9个缺接触面证据、3个阶段角度不合格；strict交付0，无CONTACT接纳、下降或闭爪。Task4071.461以NEAR_FIELD_SURFACE_VIEW_REQUIRED终止，phase期限4154.939尚余约83秒。新Task诊断最近16事件中15条join_accepted，末1条为终态后的owner_changed检查拒绝，末source4070.825身份截止4075.825，退休事件晚于终态，是owner_changed而非上轮expiry。故本轮不能说GEN52修复了碰撞或证明连续长期等待，也不能把原异常归为目标丢失。

wrapper退出6、recorder退出0且完整封口failure；上位机自身手动回执和selection13 inactive已核。持续授权active revision54保持，当前生产为GEN52。下一步离线核对由支持面约束的注册与原位有界重采交接，未制作/部署GEN53，不自动重复旧运动，实物成功仍未确认。


## GEN53 原失败输入、支持面配准和测试等待排查（2026-10-18 UTC）

原G52 R18的RGBD/mask/TF与806个raw点完整回放：raw盒形资格通过且模型SHA与历史记录一致；原融合资格仍因历史point1056超完整模型3.182664毫米拒绝。原ICP产生约6.337毫米切向修正；原identity又在高度上冲突。候选仅在两种原解释均与完整盒形冲突时，尝试由实测支持面法向/偏移直接决定的最小旋转与法向平移；不使用开口或候选评分选择变换，不删历史点，原配准和完整联合点门全部保留。全部2369点最大超界0.518毫米，小于原1毫米门；实际append、当前坐标变换和同原RGBD最终资格均通过。原记录诊断为离线计算证据，不证明现场真实配准或物理抓取。

新融合模型通过原生产materializer生成6个局部接触变体，所需开口47.507毫米，原物理开口50毫米；全部通过原局部解析几何门，含2个垂直下降方案、终点支持面净距3毫米。历史原G52没有接纳CONTACT或产生相应关节轨迹；当前新候选仍缺真实IK、整机场景、命令与条件实际轨迹检查，不能据局部通过直接下降。证据verification/gen53_r18_support_plane_final_qualification_r1/result.json（d8d20bd70315390f3a2e288ee6fa5ee2d5e8c7343b9b484efcfe50129a944a59）及gen53_r18_collision_index_r1/result.json（d30734e2e804f5d6b5c4f4693106b784e931e738497203752399fa5e32049b96）。

原位恢复候选只对完整结束且没有任何局部/strict通过、只缺可补测证据的结果开放一次新三帧窗口，保留原目标、阶段、历史和截止期；真正提交即消耗机会，第二次结果过期/准备取消不能再次开槽。原G52 BOX_MEASURED_GEOMETRY_CONFLICT明确不适用，不靠重采规则放行碰撞或盒形冲突。

组合focus r1的6个worker共521项历史用例通过；新增worker首case等待不结束，本轮由root中断并完整reap，整体为interrupted/未通过，不能记为564项通过。具体测试问题：第二次terminal后额外3帧使模拟时钟前进0.6秒，随后才首次进入Task，其原now-0.20秒筛选将terminal当旧数据；测试又固定ROS与monotonic而未给sleep推进时钟，导致等待无法耗尽。仅修正新测试的消费顺序并加有界模拟推进，生产候选及历史测试保持冻结，后续新focus和安装后完整回归仍待完成。r1结果SHA fd5b6f74f89fe69f8d4f0db5c4afeb84a93b0b31220d533e5776c84706de2edf。此时线上仍GEN52、manual/inactive，未开始新运动。


## 2026-10-18 PDT 请求完整重启并恢复工作

用户在前次暂停后明确要求“你先重启各节点和上位机，继续处理任务”。当前虚拟机内旧ROS节点已全部退出，SanStand/相机/串口已连接。核验已封GEN52全1065源、8967项回归及原driver binary/build SHA一致后，用原当前源码启动入口新启simulation和全栈；未重跑字节未变的GEN52回归。完整冷启验收覆盖11关键节点与master注册图归属、GUI窗口、controller运行、新SDK epoch/20条反馈、新鲜性、manual/inactive/actions空闲、配对URDF/handeye及原温度禁用策略。新session ros_log/full_validated_gen52_restart_20261019T013414Z，acceptance SHA e07ae36f5d029ba52f7b1f500eb48467cc73c3c6f0b94bff0b66029c4bd5105a；UTC目录日期为19日，本地PDT仍18日。全部11进程实际重建，无保留旧节点。

当前选择unknown/observe_return generation1，新epoch1792373681250409915。为后续计算节点更新保留7硬件/GUI进程，新gen52_current_runtime_identity.json按未来reload角色分为after4/preserved_after7，明确不表示本轮冷启实际保留过任何旧节点；SHA75eafaf263889ed8ebb8a018852b2506de7d354d5afe4c282a7fce1f59b6d78c。原旧部署回执完整保留，不用旧PID声称当前健康。

GEN53修正测试时序后的43项新增专项全部通过，49.062351秒，5个变更生产模块真实载入、1069源未变、无外部边界/残留进程；结果verification/gen53_combined_focus_r2/result.json SHA1f4edfa91777b010e37869b340f2accae6c9903a2eebf3ae45fe53f84e991a94。521历史用例的r1仍为中断，不写作完整564通过。GEN53安装及完整9010回归/部署/实物成功仍未完成。

用户确认先前下沿肢体为前臂，随后回复call_048d28e9f6584a5ea18fe04963d12d24“已移开，已停止调整”；冷启初帧仅见地面椅子，收到call_ca0a79d261b147d48ab2a6c3d1317f8d“已对准，双手及前臂已移开”后重采scene_reaimed_r1：盒子完整清晰，未见手/前臂。此图用于准备，未来真正运动仍重采并核对，不把此时历史画面作为持续新鲜许可。


## GEN53 完整回归、实物失败及用户暂停（2026-10-18 PDT）

安装后的1069源、322文件、9010项完整回归全部通过，7worker、450.617724秒；无失败/错误/跳过、源漂移或残留进程。结果SHA13a428ac36f300a18a80adb00603c09f6ee70c90342d6a847afeac125883ff8a，release SHAe9f07af55bfac1ae9fd7562d93f04748b6b2e68139f7bab3e0f645cc46ef255f。新cold身份适配独审后加载4计算/网关消费者、保留7硬件/GUI进程；部署SHAd3e8c419d724e7eb941403c2bf6d47e0bc5f4cb77dbb549f93158d6c0d16202f。

新图目标完整、无手前臂，20条SDK delta0；按持续授权启动selection2/observe_return，记录grasp_records/20261019T014854.594021Z_26025c111cc64bdf85bf143a55e2f053。真实观察运动约29.829秒；到位10独立样本稳定窗span0，qualified后4587.180627进入近场（时间前缀179237）。unknown认证三新源，remote accepted回执只认证状态转换（qualified=false/空sources），不能表述成双独立测量认证。

本轮共有7次完成nominal13-end手指/目标OBB碰撞拒绝（4左3右）及1次原deadline前提拒绝；4675.645804 Task近场截止期终止。4675.670521 Unknown目标丢失晚24.717毫秒，不能倒置成首次原因。没有CONTACT接纳、接近、下降、闭爪或实物抓取成功。记录完整failure/recorder关闭，wrapper退出6；已恢复GUI自身手动true并核selection2 inactive。最终8strict证据SHA62c2396864cff7bcbfd1d7d620f6c2de6f6cf301ed096020edeef3bbe279a9ce。

实际任务资源从启动前至终态后共250样本，11部署节点和4录制相关后代唯一归因、0身份错误，已停止采样；此总窗口含idle，尚未封分阶段性能结论，不用总平均冒充实际任务负载。用户随后明确“先暂停”：全部三分析agent中断，未见剩余离线Python探针；持续控制从active54原子改为paused55。新只读检查确认manual=true、task/actions inactive、GUI自身latched true。暂停checkpoint保存在gen53_user_pause_r1/checkpoint.json，包含1069源、证据SHA和未完成事项。后续分析/修复/回归/部署/实物尝试均暂停，GEN53节点和GUI保持运行。


## 2026-10-18 GEN54 恢复：原碰撞几何与资源瓶颈复现

用户明确允许 MAX 推理子代理并要求解决反复碰撞拒绝、提高抓取成功率。真实指令及恢复回执位于当前会话 `gen54_resume_r1/`，持续授权控制由 paused revision 55 原子恢复为 active revision 56。只读核验确认上位机手动、任务和轨迹均空闲；本阶段尚未发起新运动。

当前正在运行的 GEN53 源码 1,069 项逐字节与上次已通过 9,010 用例版本一致。已建立 `.runtime/gen54_baseline_source/` 与独立候选副本，基线复制不记作新回归。独立 MAX 子代理分别核查原碰撞、实际感知/候选链、实际任务资源。

本次原 G53 记录 `20261019T014854.594021Z_26025c111cc64bdf85bf143a55e2f053` 的 7 次完整碰撞拒绝已用原 FK、同一 frozen scene 和 SAT 精确复现。候选方向均为 70°、相对完整盒包络窄轴偏约 9.176°，完整投影宽 49.331277 mm；预检实际张开 49.8 mm，未使用接触带宽 38.317 mm 作为实际张开命令。每侧裸间隙约 0.23436 mm，小于现有指体包络每侧 0.6 mm padding，于碰撞侧重叠约 0.36564 mm。固定目标与 FK 数值相合至约 5e-10 m，不能归因于 10 mm IK 容差。原 URDF/STL 的内隙与指对中心合同亦通过独立复核，未作新物理标定。

首次算法分叉已定位：候选 `_evaluate_physical_candidate` 在物理全开状态下对 grasp 和 approach→grasp 使用 intended contact 许可；严格张开下降路径不许可该接触。原完整 mode materializer 的 44 个总候选/32 个有界候选以及原 48 次双侧不足、96 次接触片不足、17 次扫掠拒绝均已复现。原 44 个候选通过早期 gate，但把闭爪前阶段统一为无接触语义后均拒绝。

保持完整目标包络、原实测双侧点、接触高度/误差预算和 padding 的局部反例已发现：约 67.5° 方向的完整投影为 47.061174 mm，在 49.8 mm 张开下每侧 padded 余量约 0.7694 mm，连 49.0 mm 下界仍有约 0.3694 mm；原 final 接触带约 2.1400 mm、法向对称高度余量约 5.1299 mm。两个局部方向经原 mode materializer 可生成 40 个总候选/32 个有界候选，通过新旧 analytic gate。此处仅是冻结输入的几何/候选证据，尚未完成新版本 IK、全补偿关节路径、部署或实物夹持，不得记成抓取成功。

本轮盒形未获得资格，5.201% 的内部 top-mask 缺口主要是无效深度或仍落在既有预算内的像素，不能直接认定为物理孔洞；仍有 4 个有效像素略超当前预算，因此没有忽略反证或修改盒形门限。当前修复优先使用已经取得的实测双侧路径，统一张开阶段语义并在同一观测的相邻约束方向之间有限求解，不扩大补视轮数。

实际任务资源按真实阶段去除了空闲前后缀：近场平均约 4.30 核、主机忙碌率 45.12%、I/O 等待 0.60%。8 次严格 RPC 串行共 58.755 s（其中 7 次完整碰撞拒绝约 57.462 s），反馈采样合计 0.1374 s；当前主要问题是大量验证相同方向的无效候选，不是证据显示 SanStand 或 CPU 已饱和。感知阶段 RGB refinement 与 segmentation 占处理时间约 81.4%，保留为后续效率优化证据。

证据位于当前 verification 下 `gen54_collision_geometry_r1/`、`gen54_geometry_pipeline_r1/materializer_probe_r3/`、`gen54_actual_resource_analysis_r1/`。后续待完成：隔离候选最小修复、原失败全链回放与独立审核、针对性及必要完整回归、加载和新鲜场景下实物验证。旧实物结果保持 failure；新增实物成功尚无。


### GEN54 原失败的后续交接核对（2026-10-18）

- 对原 GEN53 7 份真实失败回执复现：原张开下降候选允许预闭爪接触，严格终点检查要求无接触，形成前后语义不一致。候选阶段已在隔离源码改为张开下降无接触；闭爪后的携物阶段原合同保留。
- 同一份冻结观测在原 65/70 度相邻方向之间独立测量 67.5 度，目标全 OBB 开合轴投影从约 49.331 降至 47.061 毫米；完整投影只作局部求解线索，不能当有限手指必碰撞的硬条件。
- 674 项相关合同回归、6 个 worker、14.674 秒全部通过。此为候选初版针对性验证，不是最终完整回归，也不是实物成功。补齐了此前未纳入 9,010 项范围的四份既有测试（206 个用例）及其 8 份精确 CAD 依赖。最初缺少隔离 CAD 文件的 6 项失败证据保留。
- 两个旧测试原先把预闭爪的手指/包络穿入当成功；现保留原录制和原用例身份，显式修正其期望，分别保留开口/双侧测量/支撑面正断言及精确碰撞拒绝。不是通过扩大开口或缩小 CAD 包络使其通过。旧失败、单函数 diff、SHA 和审查依据均保留。
- 原关节跟随偏差被纳入后，24 条名义连续路径通过而补偿指令参考曲线仍碰撞。因此仅修方向不能宣告链路完成。保持原门槛，在同一接触高度连通可行区间上界内保留原 ±2.676768 毫米法向证据及额外 0.5 毫米内点余量，四条既有离线候选上移约 3.30 毫米后，两条参考曲线均通过完整 14 段检查。正在复用现有高度重规划/注册/计划哈希/严格检查流程接入，原三点保留，至多增加一个高度候选且不延长原时限。
- SDK 指令参考 FK 不等于实测物理姿态；两条参考曲线通过也不构成整个跟随偏差集合或硬件响应的认证。已有残差反例和这个限制保留，不能据此把历史失败改成成功。实际 MoveIt 全机械臂检查、新鲜反馈、真实接近/闭爪和夹持结果尚待验证。
- 目前未将 GEN54 安装到运行节点，未发起新实物运动；运行端仍为 GEN53、手动空闲。

证据：`verification/gen54_contract_focus_r2/result.json`；`gen54_old_expectation_review_r1/`；`gen54_collision_geometry_r1/height_joint_window_fixed_reserve.json`；`gen54_collision_geometry_r1/height_provenance_residuals.json`。


### GEN54 最终四文件与安装后完整回归（2026-10-18 PDT）

本轮修复将候选开指接近/抓取终点的接触语义与严格碰撞检查统一，保留闭爪后携带语义；在已有方向的互补证据区间中有限测量中间方向，并在原合法接触高度区间内增加一个带原有 0.5 mm 内侧余量的候选。实际开口、碰撞 padding、实测高度误差预算、注册验证、执行检查与任务 deadline 均未放宽。原有三种高度提案保留。三项旧测试期望变更有逐项审查，原测试身份不变，原失败回执保留。

最终冻结源为 1,075 文件，四个生产文件、三项旧测试和六个新增测试/数据文件已在 GEN53 手动空闲状态下安装；尚未因此重载节点或启动运动。最终针对性验证为 836/836，7 worker，15.4413 秒；完整范围为原 9,010 + 原先未纳入全套的 206 + 本次 39 = 9,255，329 个测试文件，当前正在原工作区执行一次完整回归。不可将此处写成完整通过或实物成功。

离线真实 normalize/recheck/score 已让 32 个 bounded 输入产生 12 个有效排序项，其中第 4 个（无 endpoint IK hints 的离线 fallback 顺序）与独立双曲线检查通过的高度候选矩阵一致。仍未证明整臂路径、实际服务排序及下降闭爪成功。静态调用顺序显示共享 deadline 可能在逐候选高度重试中耗尽；原记录单次 strict RPC 约 7.49–9.44 秒，19 次的情景上界不是新版本实测。下一轮需记录实际候选顺序、必要检查耗时和首个未完成交接，不能将超时混记成真实碰撞。

最终证据：verification/gen54_final_collected_r1、gen54_final_focus_r1、gen54_source_installation_r1、gen54_installed_candidate_r1、gen54_full_parallel_r1、gen54_combined_independent_review_r1；所有日志留 SanStand。


### GEN54 完整验证、明确中断恢复与实际加载完成

329 个文件的 9,255 个用例全部执行通过，7 个 pytest 子进程均记录正常退出并被其 worker 回收。汇总父进程的工具会话返回 143，原因未知，7 个 wrapper 的实际退出码亦未知；不得将这些未知写成 0。仅汇总丢失，完整 worker/XML/导入/隔离守卫/源码与用例身份均保存。经独立核验后从原结果恢复汇总，未重跑测试；result 保留 interrupted=true、wrapper/父清理/父总耗时未知。证据为 gen54_full_recovery_r1、gen54_full_recovery_independent_review_r1 和 gen54_combined_independent_review_r2。最慢 worker 为 326.336 秒，累计 pytest CPU 2182.749 秒；没有新主机 IOwait 采样，不以空闲数据代替。

GEN54 release ec0d1c1d2ebdb88fc9c77174790190dfff71024e58fea6958b356cb9ebf5d3f8 已封口并加载。替换 task、remote、perception 与原父进程重生的 gateway 四个计算节点，保留七个硬件/GUI 节点；SDK epoch、手动模式、控制 revision 56 与原 selection generation 2 均一致，姿态差为 0。部署记录为 gen54_runtime/gen54_runtime_deployment.json（a8d57dd38bdb05988cedbcf8c14d89dc3c12ab076c9d72eac35c4152c5bd16c1）。

本轮尚未开始新的机械臂运动：首次加载后新画面下沿出现握着设备的手，已另行询问清场，原抓取授权继续有效。需收到现场答复并重新采集有效画面，之后再执行一轮 observe_return（最多一次补视，闭爪后不自动抬升）。离线方案通过不得记作实物抓取成功。


### GEN54 新实物任务已完成补视，接触计划仍未获接纳（2026-10-18 PDT）

用户回复 call_19dbb1e10b664f3dbc5d2034f03eb5ab“刚才仍在范围内，现在已移开”后，重新采集 scene_start_r4；图像未见手/前臂，SDK 稳定性和原持续授权 revision 56 经重新核对。实际启动 observe_return selection generation 3，记录为 grasp_records/20261019T031844.566032Z_249db38c06c54219b4cc46bfc70fab51。2026-10-19T03:21:01.152256Z 已封口 complete/failure，runner 退出 6；外层录制包装器正常退出不能写成抓取成功。

观察运动已完成，到位稳定窗约 0.99 秒、9 个独立样本，随后新测量取得资格。最终未接纳 CONTACT 抓取计划，未下降、闭爪或确认实物夹持。Task 在 1792380056.71237 以 NEAR_FIELD_DIRECT_TIMEOUT 结束。最终记录有 9 条消费者 strict 交付诊断，其中第 9 条为原 deadline 耗尽后的本地拒绝、无服务响应；不是 9 次完成的碰撞检查。前 8 次均为名义路径通过、predicted_command 终点右指与目标 OBB 拒绝。具体候选、尺寸、误差来源和时间占用正在用本轮冻结输入复核，不能将旧 G53 的离线可行例直接算作本轮可行。

已恢复 GUI 自身确认的 manual=true，generation 3 的任务空闲；恢复回执 gen54_runtime/post_attempt_manual_r1/result.json SHA c72befbf7fdf03d940c9ec7153619ed53b7ef3ada53ba3f8389225a074c55aa9。11 个运行节点仍为 GEN54 部署，未因此重新启动硬件或修改温度策略。

实际任务资源采样已停止：187 条样本、186.376 秒、15 个精确进程身份、无身份错误，含任务前后空闲；须按实际阶段切分后报告，不能用全窗口平均代表规划负载。原样本及结果在 verification/gen54_actual_task_resources_r1。最新结果、交付摘要及后续分析均留 SanStand，旧失败保持原分类。未启动第二次运动，下一步先确定本轮尺寸/补偿碰撞与候选调度的原因，再进行必要修复和回放。


### GEN55 用户暂停检查点（2026-10-18 PDT）

用户最新要求“先暂停”。已停止子代理后续工作，持续控制状态改为 paused（revision 57）。只读检查确认抓取任务不活动、机械臂和夹爪无活动 action、上位机保持手动；GEN54 抓取/采样包装进程已退出，无离线 pytest 在运行。未发起新运动、未查询温度、未发送关节失能。

生产仍为已验证的 GEN54，GEN55 只保存在 `.runtime/gen55_candidate_r1`，尚未部署或完成统一回归。当前精确 CAD 离线检查中，原八条路径有两条通过完整双曲线检查，其余六条仍拒绝；这不代表实物成功。FK 复用隔离回放保持数值结果和最终验证不变，函数耗时减少约 32%。

续作先处理新回放测试缺少原轨迹 header/SHA 断言，以及七个旧终点矩形碰撞预期的有证据版本化，再进行集成回放与完整回归。暂停记录和逐文件候选 SHA、证据引用、未完成项保存在 SanStand `ros_log/full_latest_gen41_restart_20261018T011222Z/gen55_user_pause_r1/checkpoint.json`。恢复前不继续修复、验证、部署或抓取。


### GEN55 恢复、精确 CAD 检查统一与安装（2026-10-18 PDT）

用户已明确恢复并允许子代理，随后允许 MAX 档位子代理继续处理。持续授权由 paused57 恢复为 active58；恢复时和安装前均确认手动、任务及两类 action 空闲，11 个 GEN54 运行进程身份不变。本节状态为源码已安装、完整回归正在运行；尚未重载计算节点或启动新实物任务。

已将完整 active/reference 手指 CAD 顶点并集作为保守分离证明，保留每侧各工具轴 0.6 mm 余量及原目标外包络。广相包络包含旧矩形和完整 CAD，连续位移半径随之扩大；不支持的模型/几何、无充分分离证据均保留拒绝。终点预筛和整段连续检查使用同一判断，终点仍明确 path_verified=false；支撑面、掌部、关节界限、双曲线、整臂服务和执行复核均保留。

原 G54 八条录制 command 的 header/wire SHA 精确复原；nominal 是按冻结 bias 减法重建，非原始录制 nominal，重新预测有最多 5.55e-17 rad 浮点尾差。只有编号 4、7 通过完整双曲线；其余六条继续拒绝，离线整臂服务为模拟，不能作为实物成功。调度回溯表明首候选第四高度在剩余 31.729 秒时已经实际检查，故未改顺序或延长时限。每次调用内精确 q 字节 FK 复用保持输出、deadline/callback 与最终量化验证一致，隔离函数耗时约降 32%，实际 RPC/任务加速仍待测。

初次集成 focus 为 1381 项、2 项失败，180.03 秒，原失败结果保留。独立核对发现同一 GEN51 旧例左指矩形重叠 1.328022 mm，完整 padded CAD 仍有 0.655282 mm 分离；原另两例仍拒绝。仅两份旧测试的九个身份显式版本化，所有原断言、fixture 和历史结果保留，并验证下游整段检查与整臂拒绝仍传播。修正后 focus 新跑 1340 项全过，48.172 秒、累计 pytest CPU 174.669 秒，采样峰值组 RSS 1818.1 MiB；另 41 项来自原独立通过 worker，逐导入 SHA 确认不受唯一旧测试修订影响，未把首次 overall=false 改成成功。

1,082 源文件的精确候选已安装到工作区，变更 3 个生产文件、2 个旧测试，新增 1 个生产模块及 3 个测试/3 个 fixture。旧源码已备份到 SanStand，字节读回核验通过。安装后完整回归固定为 336 文件/9568 用例，保留旧 9255 全部身份，7 worker/保留 5 CPU 预算，按历史整文件耗时均衡，实际结果待封口。原运行节点仍 GEN54，无温度查询、失能或新运动。

关键证据（当前 verification/）：gen55_pipeline_replay_resume_r2/review.json（6609ed94…），gen55_g51_case2_cad_probe_r1/versioned_expectation_review.json（f89ab5b8…），gen55_integrated_focus_r1/result.json（b433eeb1…，失败保留），gen55_integrated_focus_r2/result.json（af521477…），gen55_root_independent_review_r1/result.json（3e508b67…），gen55_runtime_helpers_final_review_r1/result.json（49cf487b…），gen55_source_installation_r1/result.json（5805ad6a…），gen55_full_parallel_r1/plan.json（71ada82f…）。


### GEN55 完整回归两项旧期望失败与用户指定全套重启（2026-10-19 PDT）

上一轮完整回归已正常汇总：336 文件、9568 用例，9566 通过、2 失败、0 error/skip；7 worker，墙钟 342.185 秒，累计 pytest CPU 2243.178 秒。原结果 gen55_full_parallel_r1/result.json（0a7369d4…）保持失败，未封为 GEN55 release。两失败均使用 contact_command_collision_20260930.json，分别来自 test_contact_sequence_precheck 与 test_gen38_contact_replay_staging；原失败 retimed wire 未录制，测试的每点 3 秒与 seq22/+111ns 均是显式离线重建，不能改称原始实物轨迹。

用户再次要求继续未完成任务、重启全部节点及上位机，并明确子代理使用 GPT-6 Astra MAX。本轮实际指令保存在 gen55_resume_r2/user_resume_restart_request.json（431df15c…）。前次暂停回合中断在持久控制更新之前，因此本轮读取到的控制仍为 active58，未虚构新的 paused/resumed 状态转换。11 个旧节点进程均已退出。

为先恢复已验证系统，保留独立 GEN55 候选，将工作区五个既有变更精确恢复为 sealed GEN54；新增七份 GEN55 文件留存但尚未启用。恢复计划、GEN55 原件与逐 SHA 核验在 gen55_resume_r2/restore_gen54_for_full_restart（result 063e9bc6…）。随后按本轮明确重启授权启动全套 GEN54，外盘会话 ros_log/full_validated_gen54_restart_20261020T012700Z。冷启验收（cold_restart_acceptance/result.json，2dbbec80…）确认全部 11 节点与 master 均为新进程、GUI 窗口已映射且自身发布 manual=true、任务和轨迹空闲、SDK 20 个不同新样本与新 epoch 1792459933181800618、selection generation1。启动沿用原正向 enable 配置；未查询温度、未发送关节失能、未自动开始抓取。

独立完整 CAD 复核显示旧 20260930 重建例的 command 左指终端旧盒重叠 0.996798 mm，而完整 active/reference 顶点并集保留各工具轴每侧 0.6 mm padding 后仍有 0.661937 mm 分离。两个 timing 版本均通过名义和补偿指令整段验证；关闭精确 CAD 后原拒绝恢复，下游整臂拒绝仍传播。证据 gen55_legacy_0930_collision_probe_r1/result.json（55185fbd…）。这只是离线包络/曲线证据，历史实物失败分类不变，整臂正例仍使用隔离 provider。

当前 GEN55 继续仅在候选中补充两处有证据的旧期望版本化，保留原失败/回执断言，并计划专项及新的完整 9568 项验证。运行端为本次重新启动的 GEN54；GEN55 尚未封口、尚未加载，新实物抓取尚未开始。后续必须使用本次新进程、selection、epoch 和日志位置绑定部署与新鲜场景验收，不能沿用旧进程身份。


### GEN55 完整回归通过、运行加载与初始候选新拒绝（2026-10-19 PDT）

两处 20260930 旧期望已按独立 CAD 证据版本化，保留关闭精确 CAD 时的原拒绝、下游整臂拒绝传播及原历史失败结果。42 项专项通过后，重新完整执行固定 336 文件/9568 用例：全部通过，0 failure/error/skip，7 worker 墙钟 427.894 秒、累计 pytest CPU 2770.295 秒，平均约 6.47 个逻辑核；采样峰值组 RSS 约 2.79 GiB。没有缺失/重复用例、越界尝试、来源不一致或残留 worker。此轮不比上一轮 342.185 秒更快，不能将函数内约 32% 提速外推为完整任务提速。

已封 GEN55 release（gen55_release_manifest.json，0f93bc7e…），在本次全套冷启基础上完成四个计算/网关节点加载及运行验收；七个本次冷启的硬件/GUI 节点保持原身份。运行记录 gen55_runtime/gen55_runtime_deployment.json（7e9ee665…），源码 1082 份与完整回归一致。用户要求的全套节点和上位机重启已完成。后续子代理使用 GPT-6 Astra MAX。

重新采集并目视审查现场画面，核对 20 个唯一稳定 SDK 样本、当前节点身份、手动及任务/action 空闲后，按现有持续授权启动一次新录制：grasp_records/20261020T015649.921655Z_9cb2d39358354ae78172ffacfbd29d66。实际 selection generation2/stamp1792461412654793977。初始请求 12 个 tabletop 候选全部在 locally_valid 被 GRIPPER_SWEEP_COLLISION 拒绝，8 条详细样本均为左指侵入目标 OBB（日志仅展示 8 条，不能补写其余 4 条的详细理由）；MoveIt 候选、strict delivery、Task 阶段及轨迹事件均为 0。另有远端 predict 约 5.019 秒后 ConnectionResetError/WSL_UNAVAILABLE。运行器退出 3、终止为 NEAR_FIELD_NO_HARD_SAFE_CANDIDATE，尚未进入 GEN55 补偿曲线连续检查。BOUND_AUDIT_REJECTED 的无效 plan_id 是同时记录的预览拒绝，不能据此掩盖真实候选拒绝。

当前仅能确认本次规划提前拒绝、没有实际夹持成功证据；此检查点录制仍在等待自然封口，原 result=unknown 不改为物理失败或成功。已检查任务/两类 action 不活动并恢复 GUI 自身发布的 manual=true（gen55_runtime/post_attempt_manual_r1/result.json）。当前待核局部 gripper_geometry 解析矩形与精确 CAD 的一致性及远端连接故障；无针对单例的放行或阈值放宽。实际请求统计见 verification/gen55_actual_handoff_monitor_r1/attempt_summary_1792461669639242000.json（55406328…），资源采样按实际请求与空闲窗口分别分析，不将 600 秒录制均值当任务负载。

用户新增要求“记住保持泛化性”，已记入项目 AGENTS.md：按通用几何、数据交接与控制契约修复，不写死这只物体的尺寸、姿态、高度或候选编号；验证不同尺寸/姿态/开口及应拒绝的真实碰撞。真实夹爪 CAD 可严格绑定已验证硬件，未知模型或不足证据保留保守判断。

关键最终证据：gen55_full_parallel_r2/result.json SHA256 698bbe2e661540916e7925061792a8ed1806bac8c64f05892cde3d41b04ee5a7；gen55_full_r2_independent_audit_r1/completed_review.json（aa78f332…）；gen55_release_manifest.json SHA256 0f93bc7eb5561f11407fb7cc986344e214e9f0877125bf759068a3007cfd6937；gen55_runtime/gen55_runtime_deployment.json SHA256 7e9ee66527515dfc22e919ddc754bb6742b3f5067c714aa3bceb64da2c8732b8。


### GEN55：远端依赖漏检修正与候选复现（2026-10-19 PDT）

首轮记录 20261020T015649.921655Z_9cb2d39358354ae78172ffacfbd29d66 已于 02:06:59.568980 UTC 自然封口，录制器按明确 NO_FRESH_MODE_PREVIEW/NEAR_FIELD_NO_HARD_SAFE_CANDIDATE 证据分类 failure（规划尝试失败）；不是仅凭退出码分类，也没有实物夹持成功。Task、strict delivery、机械臂/手轨迹 goal/result 均为 0；仍录有 5376 条 SDK command 镜像，不能写成零底层消息。

原始 1357 点与参数重建得到 25 proposals/12 局部候选，12/12 原 static_envelope 拒绝均复现；8 条原详细样本数值误差小于 1e-12。完整 active/reference 手指 CAD 与每轴每侧 0.6 mm padding 在 grasp 处仍无法证明分离，最佳 15 轴 signed gap 约 -8.422 至 -7.702 mm；pregrasp/approach 可分离。没有本轮旧矩形误拒的证明，不改生产、不放行；未证明分离也不等同实物相交或全局不可抓。证据 verification/gen55_initial_candidate_diagnosis_r1/result.json（b110083a…）。

用户随后明确 WSL 尚未启动，再通知已经连接。根因遗漏：启动 consumers.log 已在 1792461262.975847 报 remote 6D health check failed，但节点只报警，后续验收没有将这条依赖失败纳入必检。我方只核本机进程/反馈，没有及时核实远端可用性。首次实际 predict 连接失败为 5.018799 秒 wall/0.013567 秒 thread CPU，不能归为运动学计算瓶颈。有效请求窗口 8.295 秒，其中 7.011 秒完整资源间隔覆盖 84.52%，跟踪进程平均 2.667 核、主机 busy 27.27%、iowait 0.157%；600 秒录制尾部单列，不冒充实际任务负载。旧分析器因本例没有 Task 事件而失败，原失败保留；独立分析终验见 gen55_actual_resources_analysis_r2/analysis_reviewed.json（b1ce07b3…）。

补充 .runtime/verify_active_remote_readiness_20261020.py：绑定当前节点实例的启动 URL/depth/timeout，读取同一当前参数，GET /health 总期限 3 秒，精确复用生产协议及有序候选字段；通信、不健康、协议错误、配置或节点变化均失败。CPU/lazy-loading 能力只记录，不按固定 GPU/IP/物体条件放行或拒绝。32 项作者隔离测试及 48 项独立检查分别通过，独立审查 result 661e21b3…；当前线上验收 fb1c3c7f…通过。旧已封 helper/生产源码不改，原 GEN55 9568 项回归仍对应当前 1082 份源。

当前自动尝试入口改用 .runtime/start_gen55_recorded_attempt_ready_20261020.py：先同步运行远端检查，失败不启动录制/旧 runner、不切自动；只有新鲜成功回执、selection 和字节身份均匹配才转交原受控 launcher。当前完整运行就绪性由原冷启、GEN55 运行验收和新增远端检查共同证明，不能将后来成功的远端状态倒写成冷启时已健康。以后重启/重连须重建并审查新实例 startup binding，每次尝试都重新检查远端；此约定已写入项目 AGENTS.md。

第二次准备 scene_start_r2 看见手臂进入工作区，未生成 operator_observation、未启动尝试；其资源 r2 仅 86 条准备采样，正常 STOP，不能记为抓取负载。用户通过问题 call_f014679f0f664290a61fee6dd0e5612f 明确答复“已移开手臂，可以重新检查”。重新采图后最终使用新鲜 scene_start_r4（r3 在准备间隔后已刷新，不复用过期画面），保存真实新答复另件，不把旧历史清场回执改成新回复。20 个 SDK 样本稳定、1082 源和 11 进程一致，入口即时远端检查 26ffc99e…通过后启动新记录 20261020T023144.181886Z_4066561d96b1438aaa3f042aa8fa186c，selection generation3/stamp1792463506290702342。已取得新鲜 preview 和 GRASP_START_CALL，本节记录时仍在执行验证，实物结果待确认；资源采样为 gen55_actual_task_resources_r3，监测为 gen55_actual_handoff_monitor_r2。


## GEN55：第二次实际尝试已封口，接触方案审计交接仍未完成（2026-10-19 PDT）

- 记录：`grasp_records/20261020T023144.181886Z_4066561d96b1438aaa3f042aa8fa186c`，selection 3；2026-10-20 02:31:44–02:34:10 UTC。实际启动前新远端健康门通过，当前手臂移开回复与新相机画面核验通过。GEN55 已部署源为 1082 文件，完整回归 9568/9568。
- 结果仍为失败：`TARGET_LOST: station_compute_wait_expired_or_future`，runner 返回 6；录像与记录已关闭，上位机恢复手动、任务及动作均不活动。观察轨迹成功仅证明补视运动完成，不代表接触动作或实物夹持成功。
- 严格服务实际交付 20 次：17 次拒绝（8 次 held axes 无法达到固定目标、9 次补偿后 contact sweep 拒绝），末 3 次接受同一完整 plan/wire；共 18 个不同 plan/wire。这些调用数不能当作原始候选数。3 次响应的四个几何/运动学章节相同，但源/完成反馈采样等字段不同，后两次是真实缓存命中调用，仍更新反馈。
- 首次接受包含名义及补偿后的连续 Link6/7/8 检查、全臂 MoveIt 检查及采样有效性检查。端点完整 CAD 与原目标保守包络的充分分离量为约 0.452 mm；它不是整条曲线的最小 CAD 间隙，更不能代替其他检查。上移约 1.930 mm 是本次有界高度搜索的结果，不作为固定高度或特殊放行条件。
- 近场等待共 89.632985 s：首严格调用前 13.119103 s，20 次完整 RPC 67.673762 s，调用间 8.320654 s，末回复至 Task FAILED 0.519467 s。3 次接受分别距阶段截止 5.365097 / 4.987390 / 0.480478 s；后两次缓存 RPC 合计仅 0.109241 s。第二次回复至第三次请求的约 4.444 s 包含 MuJoCo 等处理，缺少逐函数计时，不能全归因于重复 RPC 或锁。
- 交接证据：现有流程在候选筛选、仿真准备及最终发布时重建同一方案；有效预览先发布，完整计算审计随后生成。Task 在期限前记录 `waiting for exact contact computation audit receipt`，90 s 阶段期限耗尽后任务失败，request 完成日志晚于失败约 0.161 s。封口后最新审计仍为初始预览，未找到末尾通过方案的完整审计；不可把 `PREVIEW_READY` 日志当作交接成功。
- 实际资源：近场平均约 3.785 等效核，12 核整机忙碌 39.707%，I/O wait 0.935%，外盘忙碌 14.088%，最低可用内存约 7.978 GiB；未发现整机持续饱和证据。资源采样 319 份正常 STOP、身份错误 0，bag 一次只读解码；空闲段和小于采样间隔的阶段没有冒充任务 CPU 测量。远端 request 22 预测约 0.482 s，不能把本地残差归因于 WSL 网络。
- 未完成：GEN56 独立候选正在实现精确 bundle 复用、审计先准备再发布、失败显式返回。保留新鲜反馈、所有权/阶段期限、目标包络、碰撞余量和全部原检查；当前尚未完成 GEN56 回归或部署，没有启动下一轮实际抓取。
- 原 GEN55 全部源码/证据不覆盖；1082 文件的基线字节另存项目 `.runtime/gen56_baseline_source/`，独立候选为 `.runtime/gen56_candidate_r1/`。历史报告中的旧源码路径与 SHA 可由基线清单精确对应。

核验入口（均为本次外盘会话的相对路径）：

- `verification/gen55_actual_second_geometry_r1/result.json`，SHA256 `9f4f1e90bc25a25714aabfceee1ee6d299d087923dbe7447ad0f204a3f1bf775`。
- `verification/gen55_actual_resources_attempt2_r1/result.json`，SHA256 `72e472e22a9fbaaef7fd9cb15e2d3f5a03b2dd977f608747f99805a78f5caa27`。
- `verification/gen56_handoff_fix_r1/r2_actual_handoff_analysis.json`，SHA256 `ebeccc8d346ff9c5d8b240bfc9eb47b8d3d397eb687c3e7c72c5da7b00de25c3`。
- `verification/gen56_baseline_capture_r1/result.json`；基线 manifest SHA256 `75c02bc24f59759ff62dd563350c9a1c198ded6ea0fba669e057c25460cfea2e`。


### GEN56 用户暂停检查点（2026-10-19 PDT）

用户最新要求“先暂停”。三名 GPT-6 Astra MAX 子代理已中断，持续控制已写为 paused / revision 59；未找到运行中的离线 pytest、GEN56 coordinator、抓取录制或资源采样进程。没有启动 GEN56 安装、节点重载或新的抓取；当前运行仍为已封 GEN55，1082 份工作区源码与 release 逐字节一致。

暂停只读采样确认 Task=FAILED / active=false、router 未活动、机械臂 action 仅历史 succeeded、夹爪 action 无活动项、上位机 manual=true，selection 仍为3。完整就绪采样未通过：未收到 /alicia_d/accepted_joint_states 新消息，第二次有记录的只读观察收到其余五类状态、仍缺关节反馈；router 同时报告 exact TF 已陈旧。没有据此宣称物理静止或就绪，也未在暂停期间重连、重启、查询温度或失能。该反馈问题留作恢复前必查。

GEN56 最终候选保存在项目 .runtime/gen56_candidate_r1，1085 源，修改3个生产文件、新增3个测试文件，所有原336测试文件保持原字节。第一次正式 focus 为732项、5失败；第二次为742项、1失败，661个相关旧例已全过，新增81例中80过、1并发交接时序失败。原失败和源码快照全部保留。最后将非晋升路径的内存收尾移到原短提交临界区，完整交付后不再误撤回已交付预览，并新增1个确定时序反例；作者 r4 与独立静态审查已完成，但这份最终字节尚未执行新的 collection/focus，不能记为通过。预期新例82、专项743、完整9650，均待正式验证。

9568指 GEN55 历史软件回归身份，含同一测试的不同参数组合，来自336文件；它们并非9568次实物抓取，也不都是本次方案的直接证明。相关旧例和新增针对性用例分别说明保护已有行为与验证本轮修复；完整回归通过亦不能代替实物抓取结果。

续作必须先得到用户恢复指令，核当前反馈并更新本次授权控制绑定，然后对 r4 精确字节完成专项、独立审查及必要完整回归，再安排部署与新鲜现场验收。已审运行 helper 仍绑定旧 active58/SHA，不能在 paused59 下执行或跳过该检查。完整检查点与源码 SHA：ros_log/full_latest_gen41_restart_20261018T011222Z/gen56_user_pause_r1/checkpoint.json；问题状态仍为未完成，未取得实物成功。


### GEN56 恢复后第二次暂停（2026-10-19 PDT）

用户先要求“继续处理”，持续授权由 paused59 恢复为 active60；随后再次要求“先暂停”，现已写为 paused61，三个 GPT-6 Astra MAX 子代理均中断。本轮没有部署 GEN56、重启节点或启动自动抓取，运行仍为封存 GEN55 的1082份源及原11进程。暂停检查收到20个新鲜SDK样本，Task/action/router不活动、上位机manual=true；未查询温度、未发关节失能。

上次暂停时缺失的真实反馈已恢复。第一次只读验收得到epoch1792477875793931429、近零姿态，但执行仍未确认；相机朝向地面/椅子，未放行现场。用户随后真实回复“已对准桌面目标，双手已移开”（call_382cbd037ead4911a78cebe3fca46b14:0）。新画面见桌面目标，用户手动恢复后的epoch为1792478600615163045。第二份只读参考采集reference_r2/result.json通过20唯一且稳定SDK样本，执行状态为CONFIRMED:MEASURED_DIRECTIONAL_RESPONSE；它不构成自动运动授权，实际抓取仍未开始。当前WSL依赖健康/协议只读检查亦通过（gen56_resume_r1/remote_readiness_r1），以后实际尝试仍须刷新。

最终r4候选的专项正式通过743/743（661历史+82新增），19.737秒/累计pytest CPU49.005秒，旧测试字节未改。完整回归实际执行9650项、339文件，345.839秒后以2失败/21错误/0跳过结束，绝不记为通过。22项来自独立candidate缺少GEN38历史基线surface引用与tools/replay_observation_following_readonly.py；另1项补充观察pending改变时，诊断拒绝路径被新的严格异常传播改变了返回行为。需修复诊断调用方兼容边界，不能恢复全局吞审计错误或假READY。最后暂停时r4全部1085字节仍与该失败完整回归清单一致，这两类问题尚未完成处理；精确23条XML身份/错误另存本次checkpoint目录。

安装helpers曾按active60和第一份恢复reference完成最小授权/epoch绑定，原68项和18项参考审查均保留为历史。用户手动恢复又更新了epoch，第一份参考已失效；第二份reference_r2已实际采集，但新helpers绑定/最终独立审查未完成，不能使用旧epoch通过记录进行安装。暂停前helper字节已单独保存，恢复后还须按下一次真实授权revision/SHA重新绑定，不得放宽控制或epoch检查。

证据与未完成项：`ros_log/full_latest_gen41_restart_20261018T011222Z/gen56_user_pause_r2/checkpoint.json`；专项`verification/gen56_focus_parallel_r3/result.json`（09d32029…）；完整失败`verification/gen56_full_parallel_r1/result.json`（88d2d30f…）；本次暂停reference与运行只读核验、原始失败身份和helper快照均在SanStand。9568仍是历史软件用例数量，9650为其加82个本轮新增用例；软件通过和实物成功必须分开报告。


### GEN56 第二次恢复处理（2026-10-20 PDT）

用户再次要求“继续处理”，控制由 paused61 恢复为 active62。实际指令、控制前后字节与回执保存在 `gen56_resume_r2/`；暂停后的候选与原完整失败结果保持可回溯。三个 GPT-6 Astra MAX 子代理分别继续诊断拒绝边界修复、遗漏依赖补齐及独立审查。仍要求泛化修复、原336测试不动、完整几何/补偿/连续/整臂与交接检查保留；当前GEN56未安装、未重载、未启动本轮自动抓取。

新的只读reference收到20个唯一稳定SDK样本，11原进程与1082份GEN55源一致，epoch仍为1792478600615163045，selection3、任务与动作空闲、上位机手动，执行状态CONFIRMED:MEASURED_DIRECTIONAL_RESPONSE。`gen56_resume_r2/reference_r1/result.json` SHA d2aabf85f387de7120b583b321e9a83590542d609a3f1b65348985016bd53f50；独立19项参考审查通过，但只代表采集窗口，不授权实际运动。当前节点配置绑定的WSL健康/协议验收通过，`remote_readiness_r1/result.json` SHA5992cdfce5827a6f58338bb8a5f429d67a8112e49a2efc58b6b76f207f95de60，真正启动前仍须再次获取新响应。

新相机画面看见目标，但手和前臂在桌面写字。用户随后真实回复“已移开双手和前臂，可以重新检查”（call_5dd5fe3689274de2b3d51fba19831327:0）；紧接的另一帧仍可见左上方手臂伸入桌面，因此未把该帧记为工作区已清空。两份图像、反馈及真实回复保留，离线工作继续；自动尝试前必须重新采图确认。

待处理完整失败仍是9650项中的2失败/21错误：22项集中在两份实际动态加载的缺失依赖，另1项诊断补视pending无效的错误返回不兼容。补齐依赖须固定实际源字节并纳入导入/来源稳定性核验；生产修复须准确拒绝而不能误报READY或吞掉IO/取消/超时。后续新冻结版需专项和完整回归通过，运行helper重新绑定本轮active62及reference后才可部署。


### GEN56：完整回归与部署完成，首轮实际候选规划失败（2026-10-20 PDT）

GEN56 r5 已完成正式专项876/876及声明范围内的完整回归9658/9658（339文件、原9568加90个新例，0失败/错误/跳过）。完整回归7个隔离worker实际耗时358.873秒，累计pytest CPU2435.899秒，平均约6.79等效核；范围、每例身份、来源导入与源码字节均核验。原9650项失败报告仍保留，未倒改历史结论。此次补齐两份实际加载依赖，并仅修复诊断观察拒绝的调用边界；原336测试文件字节未改。

已部署1085份源对应的GEN56版本：精确复用同输入接触方案bundle，保留新鲜完整严格服务检查，先准备审计再提交预览；诊断拒绝不冒充READY，执行审计异常仍传播。4个计算/网关消费者已按空闲契约重载，原驱动、硬件、MoveIt、相机、夹爪、router和上位机7个进程保留。此部署记录与不可改写的release分开保存，部署成功不等于实物成功。

首轮实际记录为 `grasp_records/20261020T080643.064755Z_fc9a03206f36465da6cf570135567fcb`，selection4。启动前使用新的场景图像、20个稳定反馈及当前节点配置绑定的WSL健康/协议响应；未复用旧场景作为当前清场证据。候选请求约83.48秒结束，14次严格交付均被补偿指令轨迹终点筛查拒绝（endpoint_screen_only=true；连续检查尚未执行）。没有可执行preview、Task启动或实物夹持成功。明确结果为NEAR_FIELD_NO_REACHABLE_CANDIDATE / NO_FRESH_MODE_PREVIEW，runner3；不是按单一退出码分类，也不能由14个局部候选拒绝推断全局不可抓。

录制按原600秒期限自然结束（08:16:45 UTC），外盘manifest于08:19:02 UTC完成封口。记录保持当前问题必要数据保护。上位机已确认手动、Task/router/action不活动；没有因本次失败查询温度或发关节失能。被动资源采样791份正常STOP、15个身份/0错误，实际候选计算与空闲录制尾部需分别分析，不能以全采样均值冒充任务负载。

未完成：本轮没有进入GEN56所修复的最终接触审计交接，因此不能称该交接已获实物验证。正在对冻结14候选核对完整目标包络、夹爪CAD、补偿终点以及单视图高度候选覆盖。只评估从原连续接触/支持区间推导的有限通用候选；不得伪造VALID_3D、缩小误差余量、写死物体高度或复用旧运动结论。尚未实施下一版生产修改，后续实际尝试仍须新鲜现场及远端验收。

精确证据：`verification/gen56_release_manifest.json` SHA256 784af71745650269b1d114a5f9cbba32eaa792f8cf2029825eb5a56d52a8f255；`verification/gen56_full_parallel_r2/result.json` e1877591d341b05af82102fbe46b27a8e3d3c71cb47886f988104bd6d5fc6b9b；`gen56_runtime/gen56_runtime_deployment.json` d02a3dde8f8b7d52b93ed57ce958a64526a68d11a912dd518435ffcd74995f85；实际command_result SHA256 6c9eac3fbd80b18a2186be96cc4d5186c467dc31699b51611c330dcdbd1d393a；冻结分析输入 `verification/gen56_actual_attempt1_frozen_inputs_r1/receipt.json` 247a98227f380f920d6a5b5a37a382e53bbfd1bbaa1ac22339c8aa939c5f3371。


### GEN57 准备阶段用户暂停，当前运行仍为 GEN56（2026-10-20 PDT）

用户再次明确“先暂停”。三个 GPT-6 Astra MAX 子代理已中断，持续控制由active62转为paused63；没有遗留离线pytest/probe、资源采样或抓取录制进程。暂停只读核验通过：selection4，Task/router/action均不活动，上位机自身latched手动回执为true，20个新鲜唯一SDK样本的所有关节跨度均为0。没有重启机械臂、查询温度或发失能命令。

当前运行保持已部署GEN56的1085份源，专项876/876、完整9658/9658通过；首轮实际抓取仍为已封口的候选规划失败，实物成功未取得。新GEN57仅准备了与GEN56逐字节相同的1085份基线和候选副本，没有生产修改、部署或新整套回归。

本轮后续离线复现了14条原补偿曲线的拒绝。由原连通高度区间产生52个有限备选，52次离线IK和名义接触连续曲线通过，但52个补偿终点仍全部被拒绝；因此不接入这个无效高度扩展。该分析缺原名义独立retime及整臂planning scene，不能当作在线规划或实物证明。原反推名义index9的中点拒绝发生在零膨胀实点检查，不能归因于诊断字段所带的8.04mm区间膨胀上界；无分离轴也不单独证明mesh相交。

未完成方向仅为诊断：比较补偿FK的jaw轴/姿态偏差，核对接触中心和主轴邻近yaw是否存在原完整包络/开口/双侧接触约束内的余量。不能平移tool却沿用旧contact center；不能放宽VALID_3D或误差界。恢复时须先收到用户继续指令并重绑控制，不能执行旧active62启动回执。

暂停检查点：`ros_log/full_latest_gen41_restart_20261018T011222Z/gen57_user_pause_r1/checkpoint.json`；有限几何probe结果 `verification/gen56_actual_attempt1_geometry_r1/probe_result.json`（e5e39654…）；实际阶段资源报告 `verification/gen56_actual_attempt1_resources_r1/report.md`（8f84eaf8…）；GEN57基线manifest SHA256 f570485f6f460648fc1bdc62c4804ed9ed69082e43b4b982273fcb3a57a1da3e。


### GEN57 恢复诊断与当前参考复核（2026-10-20 PDT）

用户“继续处理”后，持续控制由 paused63 恢复 active64，三个 GPT-6 Astra MAX 子代理恢复有限离线分析。当前运行仍为 GEN56；1085份源和11个已验收进程与原封存版一致，未新增生产修复、重新部署或重复整套9658回归。GEN57候选/基线仍与GEN56相同，仅准备新的受隔离离线验证工具，71项静态边界检查通过，不代表执行了新版本完整回归。

恢复初期采图仍朝地面，SDK近零且执行未确认。用户回复“已对准桌面目标，双手和前臂已移开”后再次采图仍不相符，因此没有启动；用户随后明确“机械臂已实际移动，请再次采图”。reference_r3采到新的epoch1792496619353260975和非零稳定姿态，20个唯一SDK样本，CONFIRMED:MEASURED_DIRECTIONAL_RESPONSE、motion_enabled=true。相机此时已看见桌面目标，说明这一次手动移动已由反馈和图像证实；不能将此前近零/未确认状态重写成已就绪。

真正启动前又采了gen56_runtime/scene_start_r2。目标清楚，但新图左侧前臂沿桌边进入工作区，因此image_review.json明确scene_released=false，没有创建operator_observation、切自动或启动新尝试。readiness_before_scene_r2/readiness_start_r2以及actuation_start_r2均只读：前后20SDK零偏移、任务/router/action空闲、manual=true；源、PID和反馈确认通过亦不能替代清场。已请求实际移开双手和前臂，后续必须使用新场景目录、新反馈/执行确认和新远端健康响应。

冻结上一轮失败的进一步分析：14个记录终点的jaw轴补偿位移约3.326–4.531mm，“平移一半补偿量”的中心规则全都超出原49.8mm开口对应的必要中心余量，未追加IK。按原补偿响应作刚性长边平移/小yaw的解析界，也持续存在完整active/reference CAD并集与目标OBB重叠；这是该固定响应假设的排除证据，不是对重新IK后所有候选的全局不可达结论。内部顶点见证来自required reference STL，不能据此称真实active几何/实物已碰撞，更不能删除reference放行。模型来源和真实硬件对应关系继续核对。原52高度备选全拒绝结果仍保留，不接入无效扩展。

当前未完成：取得新鲜清场并完成实际新场景评估；解释完整夹爪并集与目标包络的拒绝来源；在有可复现实质改善时再选择泛化修复。GEN56审计交接修复尚未获得实际接触执行验证，未取得实物夹持成功。

证据（相对本次外盘ros_log会话）：gen57_resume_r1/control_resume_receipt.json；reference_r3/result.json（52b8c6712fd5658eb5158b88bdb79634ca4e51b7c7c7a273fd2f1245e56adda2）；gen56_runtime/scene_start_r2/image_review.json（97565d9b98ea89bbe81ed6b6a5266730aad9b6864cef08554deaf77de746db95）；verification/gen56_actual_attempt1_geometry_r1/endpoint_bias_r1/result.json（67981b828188d3af6d3fba52a87099a2f2f25aeecb15cd47966382ed8cad3f42）；freedom_bounds_r1/result.json（4e3ada85021c9b031d96468d39594783168754778ff0f02601bb045b51044e4a）。


### GEN56 第二次实际尝试：补视完成，当前帧归属拒绝触发失效（2026-10-20 PDT）

用户在call_41f049f5ac72464d9b53f90b983531bc:0再次明确双手和前臂已移开。scene_start_r3/r4的准备均因图像超过原90秒期限被拒，未启动；随后将已审准备步骤收敛为短入口，不修改时效门。该入口独立静态审后，使用全新scene_start_r5：图像清场通过，20个唯一SDK样本与当前epoch、1085源和11PID一致，CONFIRMED且motion_enabled/feedback_ready为true，require_actuation_confirmation配置核实为true。图像采集至本次评估约37.106秒；当前节点启动配置绑定的远端健康检查再次通过。

实际记录 `grasp_records/20261020T121830.548854Z_42901245a9984d3aadafbb2965eb06f4`，selection5，12:18:30.55–12:19:30.76 UTC（05:18–05:19 PDT），已封口为failure。取得了新的FAR_FIELD_OBSERVATION_PLAN并交付审计，Task启动；唯一arm action返回SUCCEEDED/error_code0，到位9个独立稳定accepted样本、三帧测量资格确认通过。没有hand goal/result，没有contact plan或contact strict交付，不能将观察成功记作抓取成功。

首个失效源为1792498766325132608，处理阶段metric_ambiguity_rgb_identity：原匹配范围内有2个metric候选，可选matching_fragment_proposal先被rgb_instance_shifted_from_measured_target拒绝，随后原逐候选RGB归属流程抛rgb_instance_not_supported_by_depth_seed。producer于1792498766629970073首次失效，Task于1792498766731843471失败。最后有效station源为1792498765989932775；首失效时原geometry期限尚余约0.160秒，identity/phase期限亦未到，不能归因为90秒耗尽。近场request18进入geometry_registration约0.858秒后因TARGET_LOST取消，不能称本轮配准已完成，也未实测到GEN56修复的接触审计交接。

唯一bag解码在单核/单数值线程隔离下耗时4.368秒，导出必要非图像状态及3个前成功帧和1个失败帧；当前诊断共享这些导出，不重复全bag遍历。root查看了精确失败原图和最后成功原图，盒子在两帧均清楚可见，因此“目标失效”是本轮软件判定，不等同物体离开画面；RGB仍可见也不能代替深度/身份完整资格。正在对原私有depth seed重建、面积比和合并偏移做定量复现，且独立核原期限内可用的身份等待契约；尚无下一版生产修复。

失败后上位机自身latched手动回执确认，Task/router/action不活动；20个新鲜SDK样本、原11进程和1085源再次核验通过。复采图中目标仍在桌面，持续控制active64。资源观察721份/721.191秒正常STOP、15身份/0错误；其中约591.5秒为启动准备，明确排除出实际任务负载统计。前一轮补偿碰撞问题仍未解决，没有实物夹持成功。

证据：record manifest SHA256 5d82726ddea0f2d2f6ca9c66a4d20be80fc981f531af04fecc0ba2010a71bcb4；command_result 3229b15a71263d5aad63f2d694f409beb2a3faacc043e53f938555d9d4390e79；`verification/gen56_actual_attempt2_pipeline_r1/decode_receipt.json` d48b7e5534fe3b341352b29d1873a00b7689835941051f8c6835b6c9b3306025；短入口审查`verification/gen57_resume_compact_start_review_r1/result.json` 91ff0c1ed087db61a4932d85f57b4ac155188f9f15c3d8b9607e17a5561cf67d；本次检查点`gen57_resume_r1/after_attempt2_checkpoint.json` 49d5dfab9b1870b926146aaf789a37350045446419f0a9839d0fd53f97a26e94。所有本次资料留SanStand，生产算法与既有9568+90项回归版本未变。


## 2026-10-20 用户暂停：控制版本 65，GEN56 运行状态保持

用户最新明确“先暂停”。3 个 GPT-6 Astra MAX 子代理已中断，持续控制从 active 64 原子更新为 paused 65；停止后续诊断、修复、验证、部署、重启和自动抓取启动。暂停检查点：`ros_log/full_latest_gen41_restart_20261018T011222Z/gen57_user_pause_r2/checkpoint.json`。

暂停后只读核验通过：任务 FAILED 且不活动，路由器无活动/预留/待启动，机械臂和夹爪无活动 action；上位机自身的锁存回执为手动。20 个不同时间戳的 SDK 实测反馈有效，各关节在该采样窗内跨度为零。11 个部署进程身份保持，运行源码及 GEN57 baseline/candidate 的 1085 个文件均匹配原 GEN56 发布清单；没有在运行的本任务离线计算或录制进程。未查询温度、未发送失能命令、未重启节点。

本轮实物尝试记录为失败且已封口：补视动作成功，尚未到接触规划或夹持。已保存的有界数值复现将失败定位为两个原始深度候选的归属证明未通过：可选匹配的第二片段中心偏移 25.319996 mm，超过原 25 mm 门；回退身份检查中 12655 / 3160 = 4.004746835，超过原 4 倍门。原门限均保留，不能将上述证据等同于目标实物消失，也不能据此放行失败帧几何。数值复现报告已存在；独立合同分析和资源汇总尚未全部完成。GEN57 未选定或部署新生产修复，历史补偿后碰撞问题仍未解决。

恢复时先更新暂停控制绑定；原 active 64 的快捷启动入口已失效。继续利用现有冻结证据完成分析，保留完整检查和泛化要求；如需新实物尝试，重新采集现场、反馈和远端就绪证据。


## 2026-10-20 恢复 active 66：完整源测量方向与第三轮反馈时效失败

用户要求继续处理并说明三个子代理分工，控制由 paused 65 恢复 active 66。当前会话总并发为4（含主代理），因此同时最多3个 GPT-6 Astra MAX 子代理；MAX是推理档位，不增加并发槽位。三个任务现为完整源测量与泛化测试、固定站位数据交接/提交集成、第三轮反馈故障与资源分析。主代理负责集成、验证及运行控制。当前在线仍为已验收GEN56；GEN57修改仅在隔离候选目录进行，尚未部署。

第二轮冻结数据分析已经完成：原两个metric片段仍未通过原逐片段身份门，身份等待方向不成立。另一种有依据的完整当前测量来自真实原始深度格点：4个native共8643点完整属于同一个4邻接/8mm深度边连通组件，237条真实跨native边，无补点或改连通规则。原raw前景、extra-core、单像素桥、foreign组件、完整几何/refine门以及实际固定站位模板均通过；新完整测量中心偏移0.349576mm，原25mm门未改，固定模板IoU为0.991869。只证明该冻结输入支持完整测量恢复方向，尚不证明在线时效、最终提交或实物夹持。候选实现须保存全部原候选来源，只归一化已证明的成员，保留其他竞争实体和全部后续检查。

用户在 call_8c098ed1801e4190bb8d118b207c8769:0 真实回复双手与前臂已移开后，重新采集scene_start_r6并目视确认；启动前20个SDK样本、实际执行确认、原1085源/11进程以及当前节点配置绑定的远端服务均通过。第三次实际记录为 `grasp_records/20261020T132258.728233Z_de02d1b4cb99492aa6d9035ebc8af5ba`，selection6，13:22:58–13:23:52 UTC。已封口为failure，Task错误为 `TARGET_LOST: station_task_feedback_stale`，不是第二轮片段归属错误；机械臂观察姿态实际改变，不能称本次未发生运动，也没有实物夹持成功。

第三轮bag仅完整遍历一次，导出11410条非图像消息和548条图像header，未导出图像像素，耗时2.549秒/CPU2.547秒、隔离守卫0事件。523条accepted SDK录制的最大相邻源间隔110.149ms、最大源到录制到达14.262ms；报错时录制中最新SDK源仅89.133ms前。Task本地最新源门仍为800ms，但其历史最新值/回调到达时间尚未被原诊断记录，不能将录制器到达当作Task到达，亦不能直接断言驱动停发。正核查同一SDK回调后续等待规划锁的因果复现，保留原时效门。

失败后独立只读核验通过：Task/router/action不活动，20个新鲜SDK样本、原部署源和进程不变；随后上位机自身两次手动true回执确认。被动采样253份/252.464秒正常STOP、15身份/0错误，实际任务负载须仅取约54秒尝试及更精确active区间，不能用全段均值。未查询温度、未发送失能。后续先完成隔离修复和必要验证，再部署和重新采图核验；前一轮补偿碰撞仍为未解决问题。

精确检查点：`ros_log/full_latest_gen41_restart_20261018T011222Z/gen57_resume_r2/after_attempt3_checkpoint.json`。完整测量证据 `verification/gen57_attempt2_identity_evidence_r1/complete_measurement_proposal_review_r1/result.json` SHA770a288d7e1331b8df2a9062849c7e9d0acfa079fa6c907a98db6fede4f00c4f；独立合同 `verification/gen57_source_component_contract_r1/final_disposition.json` SHA5eb9efb1f0dbb6ef1574e8e83f628c93cc54a70b21dae5dcc795a5dc6a20c445；第三轮解码 `verification/gen56_actual_attempt3_pipeline_r1/decode_receipt.json` SHA4a533071059383a0d8b8c5b92dfb772676194cfe62e214efe27f806e4049e991。历史失败、未完成项及原报告均保留，全部新记录直接写SanStand。


## 2026-10-20 active 67：GEN57 完整回归、全套冷启动与观察后资格失败

用户要求继续处理并重启各节点和上位机。前次暂停在控制更新前中断，磁盘仍为 active 66，本次恢复为 active 67，不能记作已完成 paused 67。主机重启后原 ROS/GUI 已不在，初次活体检查的 ROS 初始化失败原样保留；冷态检查后使用新实例全套启动，不沿用旧 PID 或旧反馈。

GEN57 包含四份生产修改、三份新增测试，共冻结1088份源。完整源测量仅在所有原匹配完整属于同一真实深度四邻接组件时恢复，保留竞争候选、固定站位来源/期限及全部后续几何门。Task 先登记有界 SDK 反馈，再执行可能阻塞的消费者，持续保留 owner/epoch/源时间隔离、无效/溢出/姿态异常拒绝。未写死物体或候选编号，未改变夹爪 CAD 并集、碰撞余量、连续路径和最终执行门。

首轮完整9766执行中166失败：165处新增代码误要求合法 settle 必含 `accepted_positions_rad`，另1处把上下文管理器当裸锁调用 `acquire`。原七份变化源、1088映射及失败结果先无损冻结，再仅修 Task 两处通用接口：按精确 owner/epoch/末源登记连续性 cursor，后续仍检查已绑定站位姿态；机会回调仅非阻塞获取现有底层规划锁，缺失或占用则保留原 timer 检查，不新建锁。旧测试及新108用例字节均未改。

| 验证 | 精确结果 | 实测耗时 |
| --- | --- | --- |
| 首轮完整 `gen57_full_parallel_r1` | 9600通过、166失败，0 error/skip | 364.682秒 |
| 修复后 collect-only `gen57_collect_r3` | 新108身份与原集合一致，未执行测试体 | 4.463秒 |
| 专项 `gen57_focus_r2` | 33文件，950/950通过 | 129.602秒 |
| 完整 `gen57_full_parallel_r2` | 342文件，9766/9766通过，0 failure/error/skip | 309.639秒 |

正式9766为原9658加新108，身份无漏无重、源与实际导入匹配、隔离边界/外来导入为零；七worker及真实unit退出0，归属PGID全部关闭。12 CPU主机受控七worker、数值库单线程；实测累计CPU2170.904秒，采样RSS峰值约2.882GiB。这是离线合同与受控并发验证，不是实机完整链路验收。额外12个原integration用例经独立fixture接线恢复后12/12（10.145秒），绑定旧Task `96628624…`，仅作历史补充，不计9766，也不冒充现Task `7dd5bb93…` 的额外验证。

独立源码复核和完整通过后，停止栈中安装七份变化源，1088份读回与实测候选一致。GEN57发布清单为 `verification/gen57_release_manifest.json`（257e407b…）；其runtime_deployed=false对应文件安装阶段，后续全套冷启动验收明确通过：17个当前节点绑定新实例，GUI窗口/自身手动回执、控制器、相机和新SDK反馈通过。启动时PENDING/motion=false与随后手动移动后CONFIRMED/motion=true两个记录均保留。当前远端启动配置/实例绑定验收及本次模式边界前的新健康检查通过；健康响应只证明当时依赖和协议，不能代替实际预测、几何和执行。

本轮真实记录 `grasp_records/20261021T020508.229978Z_585a1fd70e7e4886a808da45a7aba646` 已封口为failure，02:05:08.231–02:06:08.157 UTC（10-20 19:05–19:06 PDT）。新鲜scene_start_r4目视与反馈/远端/模式门检查后，实际提交selection2、观察计划 `5a8d75e0ef022bdcdd1c9f63`。Task于02:05:29.268活动；唯一arm action在02:05:32.928发出，02:06:00.128返回SUCCEEDED/error_code0，实际27.201秒（提交轨迹27.150秒、21点）。随后9个独立accepted样本稳定；未发hand goal，没有接触活动phase或frozen contact plan，未取得实物夹持成功。Task活动34.886秒，整份记录59.926秒，范围不可混同。

02:06:01.143开始原3秒requalifying窗口，04.143到期，04.147撤销，04.153失败释放，错误为 `OBSERVATION_MEASUREMENT_QUALIFICATION_TIMEOUT: pending=unknown,remote`。唯一封口白名单抽取表明：双方均收到并接受请求，但截止前qualified ACK为0；12个新exact RGB-D源帧在原metric零匹配后进入fragment-group分支，反复报 `arrival_fragment_group_original_rgb_identity_required` / `ORIGINAL_SHAPE_MISMATCH`，其中11条状态在截止前发布。remote资格依赖上游unknown完成资格，这次pending没有失联证据。稳定窗口至截止40个SDK源样本最大间隔101.608ms，六关节跨度及相对settle偏移均为0，不能把本次失败归因为站位运动或已证实的反馈断流。

已定位的是原到位形状身份门拒绝，尚未证明误拒，也未完成同输入GEN56对照。原3秒门、到位/形状判据及相关方法未改；本轮尚未进入GEN57新增的qualified-station组件恢复和最终接触提交，简单复用该组件函数不足以覆盖metric零匹配的到位资格分支。用户随后要求“继续处理，为什么现在各阶段衔接处问题越来越多”：9766通过只证明已执行的离线范围，真实源帧、跨节点顺序与期限仍有集成覆盖缺口；GEN56历史尝试已通过这一资格阶段，不能统一解释成“只是现在走得更深”。旧判据未改也不能单独排除上游输入回归，需有限重建参考/到位掩膜，区分错误或不完整组件与合法视角变化，继续保持原门限和泛化要求。

本轮未记录整机CPU/RSS/IO任务采样；现有83个初始感知计时帧累计线程CPU13.136秒、单帧墙钟中位181.848ms，只代表这些实际帧。资格窗pending状态没有frame_timing，之后的空闲采样不能补造历史负载。根代理已验证原被动采样器兼容当前11个核心实例（3样本/2.064秒、0身份错误、观察者CPU0.253秒），仅为下轮采样准备，不是本轮性能结论。

失败后GUI自身两次手动true回执确认且任务不活动，录制/runner均封口；控制仍active67，用户要求继续处理，目前未派发新的自动尝试。下一步先有限重建真实到位序列，再决定通用修复及跨阶段回放覆盖；原补偿碰撞、接触审计交接实物验证和最终夹持仍未闭环，历史失败保持原样。

证据均在SanStand，未上传或清理。以下相对 `ros_log/full_latest_gen41_restart_20261018T011222Z/`：旧源冻结 `verification/gen57_before_task_contract_fix_r1/`；修复/独立复核 `verification/gen57_task_contract_fix_r1/`、`verification/gen57_root_task_contract_fix_review_r1/result.json`；完整结果 `verification/gen57_full_parallel_r2/result.json`（6f0ac9fe…）及 `verification/gen57_regression_independent_full_r2/`；安装 `verification/gen57_cold_source_installation_r1/result.json`；冷启动 `gen57_resume_r3/full_restart_r1/acceptance/result.json`（cb5a5fca…）；本轮几何 `gen57_resume_r3/actual_attempt_r1_geometry/geometry_diagnosis.json`（39491a53…）、资格交叉核对 `gen57_resume_r3/actual_attempt_r1_qualification/result.json`（4b76430c…）与实际阶段/动作 `gen57_resume_r3/actual_attempt_r1_audit/result.json`（e70c087b…）。精确路径和全部SHA、其他独立交叉核对、用户继续及手动回执见 `gen57_resume_r3/gen57_progress_documentation_r1/evidence_map.json`；本次正式写入前的旧文档压缩备份与有限清单回执见同目录 `formal_apply_r1/`。

## 2026-10-20 GEN57 到位轮廓缺口：修复与原配置离线交接通过

用户要求继续离线对照空间裁剪、查明掩码缺口并验证后续交接。原两帧已逐值复现；保留完整 native 成员、扩充可靠测量种子或改 Lab 颜色空间均不能解决。确定的机制是：目标表面零深度区域超过种子 7 像素膨胀范围后，被初始化为 probable background，并参与背景颜色模型训练，从而丢失仍在当前 RGB 中可见的轮廓。只将当前有界且已观测的 RGB 搜索域中零/NaN 深度的软背景标签改为软前景，原硬核心、实测支撑背景、边框和所有几何/身份/来源/时效门保持；不补深度、不放宽阈值、不绑定特定物体。

本轮唯一生产修改是 `rgb_instance.py`（SHA256 `3d400dd2e17f3b1ac6a2078e85c9a4b9a855d4c7402b0bc4aca291312b467b0a`）。两帧形状距离由 0.658994/1.529598 降至 0.180281/0.180572，通过原 0.4 门。重点 280/280、完整声明范围 9,893/9,893 通过，无失败/错误/跳过，用例及来源无遗漏或重复；六 worker 实测墙钟 374.495 秒、累计 CPU 2,169.431 秒，平均约 5.79 个逻辑核，采样峰值 RSS 2,615.7 MiB。旧测试中两项缺深度 prior 期望按明确新契约更新，其余保护保持；首轮 176 项中的 7 项失败原件保留，不能重写为通过。

旧冻结参考和新重建参考均通过原连续三帧与第四帧跟踪。最终 `owner_handoff_r8` 进一步还原全部 909 项历史启动参数，canonical SHA 与原启动记录一致，精确重现原 reference.source_id；使用真实 producer/remote/Task 回调完成第三帧资格确认、同源双 ACK、任务交接、qualified marker 与第四帧 tracked/ready。Task 已生成 contact_replan 消息，但回放止于内存消息收集，未执行远端预测/注册、接触规划或实物动作。虚拟消息时钟及初始测量检查点不能证明在线线程顺序和实际三秒期限。审计确认输入与 166 个导入模块读回一致、无网络/子进程/输出目录外写入。

本轮没有重启节点加载修复，没有新自动尝试、温度查询或失能命令；离线回归和回放进程已退出。历史实际记录 `20261021T020508.229978Z_585a1fd70e7e4886a808da45a7aba646` 仍为失败。下一步运行验收须重新绑定实际实例、实时反馈及当前配置的远端依赖；原补偿碰撞、接触交接实物验证和最终夹持仍未解决。

完整原因、修复契约、验证范围与精确 SHA 见 [GEN57 缺深度 RGB 初始化验证](../verification/2026-10-20-gen57-missing-depth-rgb-prior.md)，SanStand 文档镜像为 `文档/2026-10-20-gen57-missing-depth-rgb-prior.md`。证据在本会话 `gen57_resume_r3/actual_attempt_r1_geometry/` 和 `verification/missing_depth_prior_*`；最终写入前压缩备份、证据清单和镜像回执在 `gen57_resume_r3/actual_attempt_r1_geometry/missing_depth_prior_fix_r1/final_documentation_r1/`。所有实验记录保存在 SanStand，未上传或清理。
