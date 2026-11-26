# 多次补视等待失败的历史对照（2026-10-15 UTC）

用户指出问题已经出现多次，要求先查以前记录。本次对照已读取既有操作文档、仍在原路径的发布/部署回执，以及SanStand压缩回溯库中的旧审计和验证原文。结论是：观察后未完成抓取的表象反复出现，但既往已证实的原因不止一种。相同终态不能直接证明同一个缺陷复发；软件修复通过、某段实机运动通过和最终夹持成功必须分开记录。

记录根为 `/media/zhuyupei/SanStand/实验记录/Robot-Controller`。N16=`ros_log/full_latest_contact_admission_20261013T011103Z`，N18=`ros_log/full_latest_gen18_restart_20261014T012216Z`，N22=`ros_log/full_latest_gen22_restart_20261015T003700Z`。

| 阶段与原实测结果 | 已证实的问题及修复 | 验证/部署与尚未解决的边界 |
|---|---|---|
| GEN16前的第4轮：第一观察动作后，补视session等待约5.04秒失败；远端drain约5.97秒。 | 回调更新被旧参数刷新覆盖；修复并发交接，在原合同内等待真实ACK，5秒作为进度提示；恢复当前站位合法高度复验与有限候选搜索。 | GEN16组合5640项通过并部署。碰撞、真实ACK及所有权要求保留；不是整轮夹持成功。依据：`2026-10-13-grasp-gate-rationality.md`、N16 `verification/gen16_gate_rationality_audit/result.json`。 |
| GEN16第5轮 `20261013T112006…`：已做两次观察及交接，选出严格合格接触候选，却在任务接纳时报 `station_compute_wait_registration_too_late`，无夹爪动作。 | 已在有效期内登记的测量在重复检查时跨过0.8秒，被误分为来源违规。GEN17将历史来源证明与当前几何时效分开，在原身份/阶段内等待新READY后完整复验；另修登记计时、copy并发及冻结后退役交接。 | GEN17组合5704项通过并部署；原第5轮仍是失败。独立反例中的并发问题不全部归为该轮直接首因。依据：同文GEN17段、N16 `verification/attempt5_registration_timeline_r1/result.json`。 |
| GEN18第1轮 `20261014T015629…`：第一观察完成，request18接触被本地目标OBB/手指检查拒绝，request19第二观察路径通过严格服务，却在frozen交接报 `station_handoff_feedback_stale`。 | GEN19修正先取旧now、再等待参数/反馈快照的顺序；RPC后重新核原截止和归属，不截断负年龄、不放宽800ms。真实旧方法的独立测试复现。 | 5871项通过并部署。原bag没有函数内部旧now，不能声称测得了该次负年龄；下一轮在更早搜索阶段失败，没有证明这一交接分支已实机通过。依据：`2026-10-13-gen19-handoff-clock-repair.md`。 |
| GEN19第2轮 `20261014T025930…`：37个通过端点筛选的观察位只检查4个；四次真实MoveIt返回TIMED_OUT，任务启动前结束，无轨迹目标。 | GEN20保留真实超时分类；找到首条合格路径前继续原有限集合；未完成搜索发布无权限pending；补齐缓存发布的原来源预留检查，观察规划单次额度改为1秒。 | **GEN20已完成6024项组合并部署**。后续实测 `20261014T083439…` 仅执行3秒确认前缀，暴露独立bootstrap感知交接问题；GEN21对此完成6149项并部署。不能再把GEN20写成仍未部署，也不能把新失败说成所有观察位不可达。依据：GEN20文末最终部署段及 `2026-10-14-gen21-bootstrap-measurement-handoff.md`。 |
| GEN27第3轮 `20261015T075503…`：实际观察运动、到位资格通过；接触候选分别遇固定goal约束、right_finger预测OBB拒绝及计算截止，随后请求75观察搜索返回20次规划超时；终态为 `station_compute_wait_expired_or_future`。 | 原记录已分清局部候选拒绝、后续补视搜索、原station截止三个层次；request74曾成功让出搜索，不是始终未让出。GEN28随后修复盒形资格原始RGB/depth/mask与融合几何的来源混用，未改变这些路径期限或碰撞条件。 | GEN28来源修复7067项通过并部署。该历史轮未接近接触、闭爪或抬升；来源修复不是该终态全部根因的解决证明。依据：`2026-10-14-gen22-arrival-input-recovery.md`、N22 `verification/gen27_attempt3_compute_wait_trace/findings.json`。 |
| GEN28第1轮 `20261015T092659…`：重摆后新目标generation10，实际观察到站；request23找到严格合格补视路径并发布preview，约350ms后被clock pending覆盖；最终原90秒station截止。 | 已核封口bag：preview为1792056515.920104980，audit为6516.155773401，比上一READY几何截止晚8.199167ms；新READY为6516.258564233，pending为6516.269810438。GEN17保留的是接触计算，此补视候选未进入同类私有保留。GEN19的frozen交接阶段本轮尚未进入，不能称该时钟修复复发；也不能归为GEN27式始终没有可达补视。 | GEN29已实现精确五源补视计算证明、typed clock通知和消费者私有保留，新READY后仍走原完整接纳。定向343项通过；完整回归、独立最终审查、部署及实测尚未在本检查点确认。R28仍为failure，无实物夹持成功。依据：N22 `verification/gen29_recorded_handoff_diagnosis/{result,timeline}.json`、`verification/gen29_supplemental_retention_final/receipt.json`。 |

GEN20的部署状态已用原回执再次核对：N18 `verification/gen20_combined_final_r2/result.json` 为6024项通过，SHA256 `7c148cce12f2bbc92abfae142661441798d32013b5636ece36809ab44c9e62b7`；`gen20_full_storage_recovery/acceptance_r2/result.json` 为 `deployment_passed=true`、`whole_patch_deployed=true`，SHA256 `7b5964584a14ec94f651dec903abb30791288e91b56a22ecb70bea3362e16848`。旧索引的“未部署”属于历史检查点，不能继续描述当前状态。

已压缩的历史证据仍可回溯。本次只读打开 `maintenance/minimal_trace_cleanup_1791956657642651189/trace.sqlite3`，逐压缩块及完整原文校验后读取N16以下内容，没有恢复或复制大录制，也没有改写库：

| 原相对路径（N16内） | 读回SHA256 |
|---|---|
| `verification/gen16_gate_rationality_audit/result.json` | `f9a16c756e4142b424a491ce04715955aa791934cf1889f075a637ab44ab7887` |
| `verification/attempt5_registration_timeline_r1/result.json` | `4ea89bdcac0c691e314ddcec5b959e27a7ca8ff3bcc0f62d2e75d6580a0b5def` |
| `verification/gen16_success_first_actual_integrated_r3/result.json` | `92c66651fb064351130badeeb823ae11123d74dda7f1f3fc37c2313ae520a4ed` |
| `gen16_deployment.json` | `3ad18767f245e362a2c9be375712c2e4484659e474177f6fc9532522b17d0a99` |
| `verification/gen17_station_admission_actual_integrated/result.json` | `e0c33b9fcd8223e8dc6624f63970673e65b57df4e41b60bc58c5d5779667178f` |
| `gen17_deployment.json` | `b621a3c9912a9917d38f20ee6158731ad605399ce5bc875434ce5a8bd5a0227e` |

例如旧GEN16审计原路径已不再单独存在，但原文及其“5秒ACK等待/远端drain”的证据仍完整保存在库中，不能记为证据缺失。可用项目 `tools/minimal_experiment_trace.py read` 加上述数据库和完整原相对路径读取；命令会先验证内容。完整历史bag是否可恢复以各自删除回执为准，文本可读不意味着原录像仍在。

本次更新只写操作文档、SanStand镜像和回执。用户仍要求优先解决初始视角定位并尝试直接抓取，只有初始证据不能满足时才补视；该偏好不能通过省略真实资格、碰撞、所有权或时效检查来实现。下一修复应以具体旧/新回调反例及原录制证明因果，再做独立回归，不能因错误名称相同而重复修改已正确工作的门。

## GEN29 当前补视交接缺口：录制与离线因果证据

`N22/verification/gen29_recorded_handoff_diagnosis/result.json` 绑定封口manifest、bag、原request23审计及独立时间线；其SHA256为 `5abf72749df3e7812a7cc1a6c5d26dd8f5e3e473fe83886001b4a1e2d3877999`，`timeline.json` 为 `0d411b978381601dd47a1b2e7ec479bf74c098d67faa5f8121ea5aeec5421e47`。公开preview窗口精确为349.705458ms；`EXECUTION_FROZEN`表示活动任务期间预览不自升执行权限，本身是正确边界。bag记录的是消息接收顺序和原来源时间，不能还原任务内部每次线程调度；原源码三种audit顺序的确定性红测均丢失补视候选，补足可复现的因果证据。

修复只保留无执行权限的原候选和已登记来源证明，独立校验实际观察snapshot的全部五帧；不把它归为三帧接触证据。当前测量过期时公开几何仍无效，必须等待同owner的新三topic READY，再走原audit、来源时效、站位/epoch/手动撤销、路径和原子交接。context检查跨过0.8秒时等待新READY，迟到audit或尚未完成的fresh current witness不能丢掉合法计算；真实loss、冲突来源、deadline及实际执行发布仍关闭例外。

旧实现核心红测为3项全失败；另发现并保留了首轮权限检查拒绝后第二轮变为允许、可能越过publication barrier的2项真实红例，修复为本次检查拒绝即返回原拒绝结果。最终定向 `gen29_supplemental_retention_final/receipt.json` 为343项通过、零失败/错误/跳过、源码前后不变，SHA256 `f0295fde73cf2a4b1aa5660d8bf3137bb153ad4913f3a4195aec68044fa15a99`。它涵盖真实五帧fuser、模式节点MRO、原子审计写入和任务audit回调、私有候选交接，以及执行第一条发布前的权限关闭。测试全部隔离ROS与硬件，不能替代实物结果；本段没有预写完整组合、发布或部署成功。

## GEN29 后续实证：已部署，第二补视完成后出现不同的身份拒绝

以上“完整回归/部署待确认”是较早检查点。后续完整组合已通过 **7125项、970份来源、234个测试文件，0失败/错误/跳过**，独立最终review和发布封存完成，三个计算节点及gateway部署成功，7个硬件相关进程身份保持。用户先要求回归后暂停，随后恢复；当前持续授权为active revision28。本段绑定真实后续回执，不改写此前失败、中断或暂停记录。

| 后续记录 | 已证实的经过 | 与旧问题的区别及剩余限制 |
|---|---|---|
| 11:05:25 UTC `20261015T110525.253447Z_e1d666e812c3463a87244da38f9833ee` | 现场准备超过90秒失败后，根线程误调用wrapper；runner因缺少operator_observation在ROS/动作前退出，仅只读recorder被SIGINT封口，active_seen=false。 | 原分类为complete/interrupted，runner1、recorder0；不是机械臂实测轮，不能改成failure或success。启动守卫说明与原回执保留。 |
| GEN29第1轮11:12:26 UTC `20261015T111226.886093Z_0a4de2be16394344b0fa84a6ad2f8318` | 新generation11。实际第一、第二观察运动及第二站位三帧资格通过；约16秒后producer报 `station_compute_recovery_rgb_identity_required`，任务随后报handoff TARGET_LOST。 | 固定站位模板mask IoU 0.810808807低于0.85，颜色/轮廓距离阈值均过。当前帧仍fresh，处理跨上一READY截止49.619ms后恢复证据成为必需。与GEN28候选被pending覆盖、GEN27搜索耗尽、GEN19frozen取时问题不同；不能据同名TARGET_LOST归为旧缺陷复发。 |

本轮确实跨过旧第二补视交接停滞的位置，但公开bag无法区分正常public准入和GEN29私有保留恢复分支，不能把第二运动通过称为私有竞态分支的完整实机验收。当前首失来自generation11，bag开头旧generation10支撑面丢失已排除。记录显示恢复调用已走过支撑/唯一候选检查，直接拒绝是完整轮廓身份；不是已证明的支撑面失败、注册RMSE拒绝或90秒station截止。

用户看到目标侧面并询问灯光阴影。精确源图与mask/深度对照已导出；站位180份接受反馈范围为0，但未进行受控光照对照。只能确认分割轮廓与固定模板不够一致，不能确认阴影或光照是原因。失败后发布空mask表示不再提供有效目标，并非物体物理消失的证据。R29正常封口failure、runner6/recorder0，未记录闭爪/抬升，无实物夹持成功；当前generation11已恢复GUI手动，任务/路由/动作inactive，问题继续待定位。

| 后续验证/实测依据（N22内） | SHA256 |
|---|---|
| `verification/gen29_combined_r1/result.json` | `63ba5bc62af0e838505b1e42f0ef09263c1cae43844e97327b5a4c4539c73c2b` |
| `verification/gen29_final_independent_review/review.json` | `c2fc548d94005d8c1234f8b8175b772f93ffe5e9e422cdb35f49cf3359802657` |
| `verification/gen29_release_manifest.json` | `1551ea57d087b221fed4f6d59c8ce176c7a2e2d5398aa306829af3aa51506666` |
| `gen29_deployment/result.json` | `10beaf62b2f430b990c749802879fe18df32a5df67a03faf5ddee7599cbc56b5` |
| `verification/gen29_attempt1_loss_diagnosis/findings.json` | `b09eedc841b0ceabd192a99aab7b578032d941ba47fd20903d69f2937489f9ae` |
| `verification/gen29_attempt1_shadow_frames/result.json` | `0fad4e0e41bfe967131b6c09bf9bc33df575d3d045c111a6055fa70d05093c23` |
| `gen29_attempt_1_after_manual/result.json` | `92046839e657e26d37f5510a355915ae4e1ac50971fd21389a28955e0165231b` |

完整两份record的封口、原分类、恢复授权和SHA见主操作文档新增“GEN29恢复、正式部署与第1轮实测”段；本次只更新文档、外盘镜像/索引和before/after回执，未改生产、测试、当前控制或原实验依据。


## 全栈重启与GEN30当前帧归属诊断（2026-10-15 本地 / 10-16 UTC）

用户在诊断期间暂停为revision29，后明确要求「你重新启动各节点和上位机，然后继续处理任务」，并确认SanStand、相机和串口连接到Ubuntu。新会话C=`ros_log/full_latest_gen29_restart_20261016T000728Z`，持续授权active revision30；11个核心节点及上位机已按冻结GEN29全栈重启并验收，真实反馈、新epoch和图像更新通过。一次附加策略读取出现manual=false后已恢复，最终r3证据为GUI自身manual=true、IDLE/inactive；不能声称全程始终手动。最新画面仍有手臂，未以设备连接回复替代清场，本次没有启动抓取。较早暂停检查虽然软件inactive，但没有取得fresh接受关节样本，不记为实物稳态证明。

新离线证据进一步区分两个未完成事项。初始request1三帧用原资格入口有限重建，仍在完整矩形支持处返回 `BOX_TOP_NOT_RECTANGULAR`，没有进入最终定位误差/开口/路径验证；原完整在线资格审计和全量参数缺失，重建限制保留。原视觉搜索的外边组合角覆盖0.48低于0.5，内侧印刷边另有顶面外延矛盾，不能只调低阈值。第二补视三帧中，原几何合法匹配片段独立细化都只保留局部轮廓（固定模板IoU约0.808–0.811，可信侧面种子0）；同源另一几何不匹配片段独立细化可保留侧面、覆盖原片段全部可信核心，IoU约0.952–0.993。后者目前只用于归属设计的诊断，没有绕过几何资格直接准入，没有按模板得分选mask或修改0.85门限。

同源缓存与独立调用的输出逐字节相同，但三帧不是完整异步producer/deadline回放，也不能证明光照是原因。GEN30生产修复、完整回归、发布部署及实机验证尚未完成；当前运行970份来源仍与正式GEN29相符，7125项是既有GEN29封存测试，不是GEN30通过数。原R29仍是第二补视后身份失败，无实物夹持成功。当前完整实例归属设计及独立审查继续，初始直接抓取优先的用户要求保持。

详细数值、限制和哈希见 [GEN30诊断与全栈重启检查点](2026-10-14-gen22-arrival-input-recovery.md)。主要原件为N22 `verification/gen30_initial_view_box_replay_r1/result.json`、`gen30_initial_view_visual_trace_r1/result.json`、`gen30_current_fragment_ownership_r1/result.json` 及C `cold_restart_acceptance/result.json`、`manual_restore_after_restart/result.json`、`idle_gui_camera_r3/result.json`、`finalization.json`；文档镜像读回回执为C `document_update/receipt.json`。


## GEN30 完整回归进行中（2026-10-16 00:57:49 UTC）

本地源码已加入当前完整实例归属和全部原始融合样本的边界绑定；工作流定向353项通过。完整组合已实际启动，979份来源、246个测试文件（原234+额外修改旧测试7+新增5），要求原逐文件用例数不减。首次scope预检失败未执行测试；runner/sealer范围并集已修正并经独立静态审核。截至本检查点尚无组合 `result.json`，不能记为完整通过或发布批准。

历史第二补视三帧仍全部因 `current_fragment_outline_interior_conflict` 被当前helper拒绝，已核对的原初始三帧仍为 `BOX_TOP_NOT_RECTANGULAR`；这两个未完成事项没有被定向测试通过代替。C会话GEN29全栈重启已成功，GEN30尚未部署，本轮离线工作没有启动新运动。详细证据与限制见主操作文档同名检查点；镜像及SHA回执为C `document_update_gen30_regression_running/receipt.json`。


## GEN30 组合失败已分类，定向修复通过但未完成发布（2026-10-16 01:21:16 UTC）

完整r1结果为7476项、173失败、7303通过，0错误/跳过。共享station fixture只更新ObjectPose外层时间戳，真实binder据旧pose_base/pose_camera stamp拒绝；READY缓存实际齐全。direct-buffer fixture另缺真实pose headers与逐源READY；补齐后，CPU mock跳过planning证据检查的独立失败也已通过调用真实检查修复。仅4个旧测试文件改变，不放宽生产门、不伪造audit。原失败10文件加2个helper全文件共500/500通过，逐文件用例数保留；修复后的完整scope截至本检查点尚未重跑，不能记为发布通过。

第二补视三帧每帧42条跨片段对角边，经精确历史rectification映射核对，均来自矫正前SDK aligned-to-color source栅格的4邻接，两个正交中间格均为结构性未映射画布。此证据解释拓扑断裂而不填深度；source绑定实现正在进行，尚未发布，也不能只凭邻接认定同一物体或合格抓取。初始视觉区间r2撤回r1关于整边包络及排除整参数族的完整性推断，保留第三帧24候选族后保守开口约99.239mm大于50mm，仍需提高定位精度；真实RGB重采样总误差与全族反证仍待解决。

当前GEN29只读检查为manual=true、IDLE/inactive、generation1、同戳相机流更新，未启动新动作；模式仍waiting_for_target，未取得新清场凭据。GEN30未部署。证据为N22 `verification/gen30_combined_r1/result.json`、`gen30_rectification_topology_r1/result.json`，以及C `verification/gen30_station_fixture_regression_r2/`、`verification/gen30_current_interval_family_r2/result.json`、`idle_during_gen30_repair_r1/result.json`；具体根因与限制见主操作文档同名检查点，文档回执为C `document_update_gen30_fixture_repair_checkpoint/receipt.json`。


## GEN30 最小发布范围、预热兼容修复与完整 r3 运行中（2026-10-16 01:59:13 UTC）

本轮已把“第二补视可见侧面仍身份失败”定位到精确源采样拓扑：三个历史源各 42 条跨片段边在校正前四邻接，校正画布正交缺口均没有源映射。最终只恢复当前 source4 实测组件，不填深度、不借旧 mask；原质量、位置、extent、固定模板 0.85、0.8 秒时效与下游各门保持。未发布 partial-outline/boundary 消费链及相关 fixture 研究已归档退役，既有文件恢复 GEN29；当前只改两个既有生产文件、新增两个纯 helper 和四个测试文件，原 234 个测试文件未改。

历史三帧最终 owner IoU 为 0.954378/0.951508/0.990412，普通 OBB 通过；原盒形仍为 `BOX_TOP_NOT_RECTANGULAR`、`BOX_TOP_CONTOUR_INCOMPLETE`、`BOX_TOP_CONTOUR_INCOMPLETE`，没有一次抓取或实物成功结论。实录叠加 144 像素独立同色邻物的有限合成反例真实触发新入口，被完整 raw source 组件检查拒绝；不是新物理实验。对应 N22 `verification/gen30_source_connected_owner_r4/result.json` 与 `gen30_reachable_source_neighbor_r3/result.json`。当前初始视角的上方角缺深度、原视觉矩形资格及最终定位问题继续未解决，v2 区间研究不属于本次发布。

完整 r2 为 **7149 项中 5 失败、7144 通过**。五项同属原 face-freeze lock 测试，根因是可选拓扑预热把恢复专用 profile 字段变成全局普通识别 gate；相同 fixture 仅换 GEN29 node 则 5/5 通过。现仅隔离 `cache.offer` 的 `ValueError`，原 source activation 校验与恢复 `cache.require` 严格校验不变，原五项测试字节未改。5 原＋3 新边界＋24 既有 GEN30 共 **32/32 通过**；r2 失败原件保留。因果、修复与冻结证据为 N22 `verification/gen30_optional_prewarm_cause_r2/`、`gen30_optional_prewarm_fix_r1/`、`gen30_optional_prewarm_freeze_r1/`。

完整 r3 已启动，976 份来源/238 个测试文件，scope SHA `ea46204fd42dddb6ed240d184b67665a6ba591deae70568dc15ce2314301cbfb`；本检查点尚无最终 result，只记运行中。GEN29 最近已保存状态为手动、IDLE/inactive，本轮无新运动，GEN30 未部署。具体数值、剩余观测缺口和误差限制见主操作文档同名最新段；汇总 C `verification/gen30_final_diagnosis_r2/diagnosis.json` SHA `d70f277d4dc11039750c1ae409e1e95af5e612562af0fc247a5cc77f24d19654`。本次镜像回执为 C `document_update_gen30_scope_r3_running/receipt.json`，未修改控制/进度/运行指针或冻结源码。


## GEN30 已部署后的第1轮：可见顶面、盒形拒绝与第二补视规划耗尽（2026-10-16 02:53:39 UTC）

完整r3已封口7152/7152通过，976来源、238文件，原234文件7125项原数保留；独立审查、发布与三个计算节点部署均完成，八个硬件/GUI进程保留。r2的7144通过/5失败保持历史原意。正式发布N22 `verification/gen30_release_manifest.json` SHA `c6554435fafe0589e73910e928439204654cd6e7edba993ad7ecd7df509f837f`，部署C `gen30_runtime_deployment.json` SHA `cf826a271a2252f4d340d0d2404e5af0631604d8166241031ad99f34529e7f3e`。

新实际轮 `grasp_records/20261016T021226.502516Z_0494c8bc84a34a74933e8eae122dd1f4`（generation2）第一次补视已运动、测量合格，第二补视仍在规划时以 `TARGET_LOST: station_compute_wait_expired_or_future` 失败，已complete/closed/failure，runner6/recorder0；未闭爪/抬升。初始源缺原box完整audit，不能以第一次补视的 `BOX_TOP_NOT_RECTANGULAR` 回填它。后者在线填充98.6556%、顶面RMS0.5495mm；一角距离超容差0.08135mm，另两边仅2/10和6/10支持。0.473574角分数是距离函数，不是可见像素百分比。上边762个mask像素raw深度为零；右边200个有效点低于拟合顶面1.524–2.198mm，被原±1.5mm顶面带过滤。RGB轮廓清楚并不说明定位误差已充分约束。

90秒规划阶段保留241条ready/tracked，源年龄最大0.4691秒，模板IoU最小0.9285；39个strict execute=False候选检查均超时/goal sampling失败，共63.509秒，首次lost在phase deadline后0.0596秒。故本轮应诊断规划搜索与期限分类，不能归为历史同一种轮廓丢失，也不能据规划超时认定姿态数学上不可达。确切边角重放和时序限制分别见C `verification/gen30_attempt1_closed_evidence_r1/first_observation_box_trace.json` 与 `verification/gen30_attempt1_timing_diagnosis/observed_timing.json`；主操作文档同名检查点保留数值、SHA与未完成事项。

实验后GUI确认manual=true，20样本核验任务FAILED/inactive；用户暂停revision31及最新恢复active revision32分别保存于C `pause_after_gen30_attempt1_20261016`、`gen31_resume_20261016`。恢复检查仍为手动/FAILED/inactive，未声明新清场。GEN31设计/修复尚待验证，没有实物成功；本次文档与外盘镜像回执为C `document_update_gen30_deployment_attempt1_checkpoint/receipt.json`，不改控制、进度、运行指针或生产源码。


## 完整代码独立备份已发布；GEN31 仅继续软件修复与回归（2026-10-16 04:32:27 UTC）

[独立 Release“2026.10.16日未完成补充视角观察代码”](https://github.com/keniggg/Robot-Controller/releases/tag/snapshot-20261016-unfinished-supplemental-view-code) 已发布，5 附件远端下载 SHA 全部匹配；原 41 条 refs 未变，只新增快照 tag，默认 latest 未变。完整代码是实际名 `2026.10.16-unfinished-supplemental-view-code.tar.gz`、中文显示标签同 Release 名的约711.3 MiB附件（745,840,117字节），SHA `d7f60fda328a34b60355a65b53e0dea1377c657d7fa278647f5dab13c7ac24ad`；自动 Source code ZIP/tar.gz 只是基础提交，不是本次完整快照。52,420条目将实际工作区与IDE根工作区独立保存，含未提交/未跟踪 GEN31、三份权重、本地运行库与外部标定配置，恢复限制见 `RESTORE.md`。

当前 GEN31 仍是未完成验证、未部署的软件工作，运行仍为 GEN30，原实物 failure 保留。用户最新继续处理仅恢复软件修复与完整回归，**完成后暂停，不部署、不抓取**；备份请求记录运动控制 paused/revision33，本次不修改控制或运行指针。单次代码上传不改变实验记录 local_only。远端封口证据为外盘 `maintenance/source_snapshot_20261016_unfinished_supplemental_view/github-verification.json`（SHA `8b34a69abe15589053e8c1cc15dbd566df073debcf3f3e4830806baaa077295a`），完整范围与恢复说明见主操作文档同名段；本次文档镜像回执为 C `document_update_gen31_snapshot_and_pause_scope_r1/receipt.json`。


## GEN31 软件恢复、精度补视与完整回归运行中（2026-10-16 06:49:41 UTC）

用户最新继续处理只恢复软件工作，运动控制保持paused/revision34；**修复和完整回归完成后暂停，不部署、不抓取**。范围回执C `gen31_repair_only_resume_after_pause34/receipt.json`，旧完整代码备份和实物failure记录保持原意。

初始真实源现在可保留两个有完整误差预算的盒形假设，但未知内区175无回波+19预算内测量仍未解决，结果是precision-only、model=null；名义窄边加配合间隙42.445mm，全部误差族57.540mm超过50mm，故只能引导补视。新入口逐一重核原RGB/depth/mask、标定、TF、geometry、目标与请求，不把候选当接触/碰撞模型。历史第一补视原融合实测geometry仍冲突3.862mm，不能称真实外伸或抓取已成功。几何来源与限制见C `verification/gen31_geometry_handoff_r1/result.json`。

补视家族调度、原期限预算分类及发布后下一轮轮询误报TARGET_LOST已完成软件修复；真实跨节点交接测试仅报告预算失败且无动作。定向planner311、geometry119、route98各自通过，范围有交叠不能相加；六斜视正例只是旧schema1兼容。完整组合N22 `verification/gen31_combined_r1/`正在运行，989来源/247文件（保留原238文件7152项，新增9文件），尚无最终result。scope SHA `bf94e4ecb3c1fc29756ff7f6272c6b8f8749be35b513b3253ebef42d4d386683`。最终通过/失败须另行封口，运行仍GEN30，本次无部署或实物尝试。详细审查入口见主操作文档同名段，镜像读回回执C `document_update_gen31_full_regression_running_r1/receipt.json`。


## GEN31 完整离线验证与独立封版完成，软件工作已暂停（2026-10-16 07:04:23 UTC）

GEN31完整离线回归现已封口：**7329/7329通过，0失败/错误/跳过**；989来源、247文件，原238文件每文件计数不变共7152项，新9文件177项全部执行。独立审查核最终XML、全源SHA和精确scope后无阻塞发现。完整结果N22 `verification/gen31_combined_r1/result.json` SHA `40eb95ed14d8aecfcbbd8bf994983bb6c03bcaec64e19caa4190f05a7d311812`；最终审查C `verification/gen31_final_independent_review_r1/review.json` SHA `1b893f1ca0bb1ebc377e87ff223dd4a67d63de6df9870992d02903d7595a8bf8`；离线发布封版N22 `verification/gen31_release_manifest.json` SHA `d335569579dda64b91496182aa53ce55641268081b3b0130af28be5460612289`。

软件工作已按用户要求暂停，control paused/revision34，GEN31未部署、当前运行仍GEN30，本轮无新抓取或实物成功。最终只读检查C `gen31_completed_pause_idle_r1/result.json`为GUI自身manual=true、task/router inactive、无活跃action；没有采集新鲜关节静止证据、没有新清场确认，未写参数/发动作/查询温度。软件暂停凭据为C `gen31_completed_software_pause_r1/receipt.json`。额外GitHub核心代码分支发布单独待远端核验，不恢复运动。

已解决的是软件的RGB盒形误差包络/精度补视入口与补视调度及预算失败交接；初始实际完整预算57.540mm仍超过50mm，只能得到model=null的补视目标；历史第一补视融合点冲突3.862mm仍拒绝。Hough联合实际证据仅观察用途，不能写成一次抓取或实物成功。总诊断C `verification/gen31_recorded_diagnosis_final_r1.json` SHA `f6fe9082305cfa19282b1b0acb2d7a95766b8c45d7a7c716c37d9fe4702a598c`保留全部限制。主操作文档同名段载明完整结果；本次原文、外盘镜像和暂停当次采样副本的读回回执为C `document_update_gen31_completed_offline_pause_r1/receipt.json`，未改冻结源码或控制指针。


## 原未完成快照的 GitHub 核心代码分支已发布并验证可读取（2026-10-16 07:06:54 UTC）

用户额外要求把先前上传快照的核心代码发布到可浏览的新分支，现已完成：[源码分支入口](https://github.com/keniggg/Robot-Controller/tree/snapshot/2026-10-16-unfinished-supplemental-view-code)，分支名 `snapshot/2026-10-16-unfinished-supplemental-view-code`，固定[提交 `9e8bc2ee5b41f73fd99b39068a72888191354e9f`](https://github.com/keniggg/Robot-Controller/tree/9e8bc2ee5b41f73fd99b39068a72888191354e9f)。2043份代码/配置/文档来自先前已核验的未完成版归档，加3份说明和清单，共2046个Git文件；fresh clone逐blob SHA256读回全部匹配，该次记录的40条既有refs不变，只新增该分支。没有切换或提交原两个工作区。此为核心源码浏览入口，模型权重、原生运行库及完整恢复材料仍以原Release的约711.3 MiB完整附件和 `RESTORE.md` 为准。

实际 GitHub connector 已用 `fetch_file`、显式 `ref=snapshot/2026-10-16-unfinished-supplemental-view-code` 读取[regular_box_inference.py](https://github.com/keniggg/Robot-Controller/blob/snapshot/2026-10-16-unfinished-supplemental-view-code/src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/vision/regular_box_inference.py)第451–480行，返回的函数源码与原快照片段和远端blob精确一致；这确认连接器可直接读源码，不只是下载附件。原[Release说明](https://github.com/keniggg/Robot-Controller/releases/tag/snapshot-20261016-unfinished-supplemental-view-code)已增加分支入口，前后tag与附件列表不变。

**这个分支是此前上传的“未完成补充视角观察代码”快照，不是随后7329项全部通过的GEN31修复封版。** 后续修复通过版继续按上一节保留在本地及SanStand的软件封版证据中，未部署、未抓取；没有把后来的通过结论赋给旧分支。新增分支发布不改变通用实验记录 `local_only` 策略，也不恢复机械臂运动。

远端完整读回凭据为外盘 `maintenance/source_snapshot_20261016_unfinished_supplemental_view/browseable_core_branch/github-branch-verification.json`，SHA `4b94e1565b8ac4f5f322f720a95acf7de1faba31335ecd379a4a0377fcfca424`；同目录 `connector-read-verification.json` SHA `3620a7e121061e7b1f7e945fa068a29f6a36416bae449a4581475f3c10ecdcf5`与`connector-fetch-probe.json`保存真实连接器调用。软件暂停的最终封版引用现由C `gen31_completed_software_pause_r1/receipt_sealed.json`保存，SHA `304eae5137c5591df96e5e5e472a0e4d1e008a806b07a8fce898d2d80e388d14`，control paused/revision34、runtime GEN30、GEN31未部署。文档前后SHA和外盘镜像读回见C `document_update_snapshot_core_branch_complete_r1/receipt.json`；本次仅文档更新，未调用GitHub或ROS、未改源码/测试/控制指针。


## 用户恢复抓取授权后 GEN31 已部署，启动仍待新现场确认（2026-10-16 07:20:32 UTC）

用户最新“现在可以执行抓取任务”已恢复部署与实际抓取授权，控制active/revision35；此前暂停/未部署记录保持历史原意。恢复指令在C `gen31_grasp_resume_20261016/operator_resume_instruction.json`，不把旧清场回复当本次现场确认。

GEN31现已部署：C `gen31_runtime_deployment.json` SHA `6099127587e829af0699cbc5d5ac86080d16c49537d562ce99037ec7de031134`，绑定7329项全通过封版；三个计算节点加gateway共四进程替换，gateway原父保留，其他七进程保持。部署未发运动/力矩/温度查询。部署后C `gen31_idle_after_reload_r1/result.json` SHA `5433f4d55c7a009190ce845242098c81d1c08ba6298949ad08782f5ad8cb2699`通过20份关节样本、manual=true、任务IDLE/inactive、989源和进程核验；C `gen31_deployment_finalization.json` SHA `ab57d1902961cc20c858e5e11165067c22e5fc35ee354bdc3f2fb7db2d84d49a`完成交接。封版原runtime pending不回写，由新部署记录表达后续事实。

此检查点实际抓取仍未启动：scene_r1虽无手但已过期；scene_r2视觉复核记录左桌沿有人拿物品的手，clear_for_motion=false，已请求新的现场清场确认。持续抓取授权有效，当前等待该具体现场情况确认，不重复索取普通授权；没有新运动/闭爪/抬升/实物成功声明。终态须另追加。文档和外盘镜像回执C `document_update_gen31_deployed_scene_pending_r1/receipt.json`保存前后SHA与当前进度采样副本；未改源码/控制/参数，未接触ROS。


## GEN31 首轮实测已封口：两次补视到位，接触碰撞检查拒绝后超时（2026-10-16 07:31:18 UTC）

GEN31已部署后的首轮实际记录为 `grasp_records/20261016T072059.176982Z_e97a66e5e6094db4ad8d455fb4b7e3b9`，generation3。用户本轮回复“已停止操作，双手及前臂已移开”后，新r3图像复核无手才启动；通用helper的historical标签保留，不能混淆本轮message_id/正文与历史答复，也不把本地记录时间当平台回复时间。

**两次补视均实际运动到位**；第二方案request17达到PREVIEW_READY并执行，已跨过旧第二视角规划到期的停点。随后最终接触候选反复因目标OBB与夹指的预测碰撞被严格几何门拒绝（14条最终拒绝），终态为 `NEAR_FIELD_DIRECT_TIMEOUT`、FAILED/inactive、failure。没有闭爪或抓取成功；预测碰撞不等于已发生实物碰撞。新接触碰撞尚在排查，不归因为未经验证的盒形外伸/定位或模型错误。

录制complete且recorder/bag/runner均已关闭；C `verification/gen31_actual_attempt_1_closure_r1/result.json` SHA `e3ac1370922aa15ae5cecc0c9bc8e0e33081484e17964799f93cdc0b0c660250`核验含bag的全部manifest文件。`gen31_attempt_1_manual_restored/result.json`确认GUI自身manual=true与inactive；`gen31_attempt_1_idle_final/result.json` SHA `21ea764a57561e41a8fb2aa2614ab66a519e1e6384700f01e92538c5c765e6d6`通过20份关节样本、989源一致，任务仍是FAILED而非IDLE。用户随后明确已手动移动机械臂，不推断具体时间/轨迹或完全回原位；后续须按新姿态、新图重规划，end_scene只作诊断。详细精确来源与限制见主操作文档同名段；文档/镜像读回回执C `document_update_gen31_attempt1_terminal_r1/receipt.json`，未改源码/控制或访问ROS。


## GEN31 首轮失败的只读诊断：盒形阶段与接触碰撞分开回溯（2026-10-16 07:41:28 UTC）

初始box审计与定位预算未保存，不能把后续失败原因代替初始原因；名义开口小于50mm和求交前common height=null均不证明可抓。首补视RGB外边不足；二补视两解释外延1.371/1.993mm超位置族＋半像素界限0.910/0.916mm，第三解释不完整，有限区间建模仍待验证。盒形报告C `verification/gen31_attempt1_box_diagnosis_r1/diagnosis.json` SHA `e80306684741be3616cc08ef1c3ed51db404a541321e59b184f80036b1ce89d8`。

14条最终接触拒绝中，12个完整预检为10个nominal通过后predicted_command碰撞、2个nominal碰撞，另2个名义目标提前拒绝。端点重建不是原MoveIt轨迹或未来实测，未确证软件bug/实物碰撞；height margin启动配置和内部“原高度上界不可用”差异仍待查。接触最终报告C `verification/gen31_attempt1_contact_diagnosis_r1/result.json` SHA `12e0c8a53ee2f2ba6704eeff720cdcae99ebcec38183df98ebb3b9ec54a90bc4`，已冻结日志节选。用户已手动移动，任务manual/inactive，新现场条件仍待确认；本次不改active35控制或源码参数。详情见主文档同名段，镜像读回C `document_update_gen31_attempt1_diagnosis_r1/receipt.json`。


## GEN31 第二轮受控停止、原结果UNKNOWN保留；参数缓存缺陷已确认，GEN32修复待验证（2026-10-16 07:57:10 UTC）

用户完成调整并移开手后，新scene_r2复核启动GEN31第2轮generation4，记录 `grasp_records/20261016T074713.951545Z_d10c0dabe64d43e7860cf877459b8539`。配置缓存缺陷已离线复现：真实Noetic＋FakeMaster的 `/grasp` 127键在缓存叶读取后，普通父读取只剩1键，高度余量返回None；权威完整读取恢复127键。证据C `verification/gen31_height_config_cache_cause_r1/result.json` SHA `48aa34f4db83a0603320e59de05a20429fa6437856da1659809567d277604288`。这确认软件机制，不代表历史内存已捕获，也不保证修复后可抓。

主流程受控StopGrasp(false)成功后，任务状态记录interrupted/stop requested，runner随后返回第二观察反馈未稳定的failure；原结果因冲突保持 **UNKNOWN**，录制complete且recorder/bag/runner关闭，不能改成普通失败或成功。第一次manual ACK后又观察到参数false，故再次恢复；最终C `gen31_attempt_2_stop_config_review/idle_closure.json` SHA `81abb055e1cb5d1bd0abce4d0433e33de89687dfa006f37623d6db3f7d15a797`为manual=true、FAILED/inactive，含bag的全部manifest文件SHA通过。此前状态波动与原unknown均保留。GEN32正在以989源基线修四处权威完整配置读取，尚未验证/部署；control仍active35，不是用户暂停。本次仅文档，详细限制见主文档同名段，镜像读回C `document_update_gen31_attempt2_stop_gen32_pending_r1/receipt.json`。


## GEN32 完整回归与单 remote 部署已封口，实际抓取待新现场验证（2026-10-16 09:14:30 UTC）

GEN32四处权威完整 `/grasp` 读取修复已完成：r1仅2067项即停止（7失败/203错误），r2完整7363项有2失败，均因离线fixture缺完整配置或共同master上下文，原结果保留。修正fixture后r3 **7363通过、0失败/错误/跳过，991源/248文件**，基线逐文件计数保留、源前后一致。N22 `verification/gen32_combined_r3/result.json` SHA `5e98094179c50aaf3709a9f95a5a2f0f942cb707fd58eac5dcd88b102f2d04cc`，封版 `verification/gen32_release_manifest.json` SHA `a4cd78e241e3c232cd858661a2c2c4e4eedc3ced85fc5ac79f5f488d07db043a`。

实际只重载remote，另10节点身份不变。原reloader及recovery r1先因已退出remote的master参数订阅残留而停止，均未启动新节点；有源码证据的恢复r2只追加取消旧caller/URI的 `/rosout_disable_topics_generation` 订阅，注册清除才启动。C `gen32_runtime_deployment.json` SHA `e9f78ff40838ee59adb16cb225cba0476015ecf61732d661f4fb06d6b87bb601`通过；新remote PID112793/start3302104/parent1707，启动完整127键、高度margin=true、手眼平移上界0.0026767676132463574m，与master当时配置一致，日志仅绑定冻结前缀。C `gen32_idle_after_reload_r1/result.json`通过20样本、991源、manual=true、FAILED/inactive、generation4/epoch不变；`gen32_deployment_finalization.json` SHA `2883222f573b446e4a95bd9dd2e1dbe76fa898d62d16401863e52011dcfe594f`完成交接。

此为部署时点，尚无本轮实物成功。active35既有授权继续，主流程按新现场/selection继续验证；GEN31原UNKNOWN及接触问题未被改成成功。历史两份用户确认夹持记录已核实为observe_return的initial_contact分支，非direct策略，见C `verification/historical_initial_contact_strategy_r1/receipt.json`，不代表本轮结果。详细失败/恢复、精确SHA和限制见主操作文档同名段；文档镜像读回C `document_update_gen32_deployed_r1/receipt.json`。
