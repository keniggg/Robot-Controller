# 单次补视首段阻塞：历史配置、两项移植影响及隔离修复

**结论：最多补视一次是用户自 10 月 16 日起选定并持续使用的配置，应保留。两项仿真移植的正式文件仍与批准字节一致，现有调用链和同轮日志不支持它们造成最近的首步无候选。已在原失败输入中复现未分辨侧面被误作收益上限的问题；保持最多一次的隔离候选恢复了端点搜索，但未部署，未验证实物抓取。**

本轮未启动或重启 ROS、未改正式源码/参数、未连接控制器、未下发动作；未访问未挂载的 SanStand。仅候选代码与离线证据有新增。

## 1. 用户选定配置及 Gen36/GEN58

| 时段 | 已查配置 | 证据层级 |
|---|---|---|
| 10 月 2 日 | 最多三次 | 早期项目方案，已被后续选择覆盖 |
| 10 月 11 日 | 最多两次 | 历史启动文档 |
| 10 月 16 日起 | 初始足够直接抓，不足最多补视一次 | 操作文档与同期归档 manifest；第二精度补视 GEN34 暂缓 |
| GEN58，10 月 21–22 日 | 仍最多一次 | 发布/实测文档明确记录 |
| 10 月 30 日至 11 月 24 日 | max=1、session_version=2、unknown/observe_return | 11 份 SSD core.log；r27/r28/r29 另有参数读回 |

详情与原始路径/哈希在 `history_one_view_configuration.md/json`。原始 10/16 用户聊天未独立找到，报告没有把项目记录冒称聊天原件。

GEN58 是发布标签，其启动脚本 `.runtime/gen58_full_cold_restart_common_20261021.py:30-36` 自身就绑定 Gen36 命名的旧启动包装。当前源码具有 GEN59 后的对侧高度约束，不能由启动器名称推断整套源码退回 Gen36。当前磁盘分支 `fix/unknown-motion-timing-20260923`、HEAD `6c6c9146b78648c36d3ca6935cbb214023e85b56`，既有未提交差异保留，不能把 HEAD 单独当作完整运行版本。

`minimal_observation_chain.yaml` 的 max=1 是有意覆盖通用默认3。此前将其描述成需要提高次数的“接入阻塞”不符合原选择；此判断已撤回。早期候选 `candidate/`、`FINAL_CANDIDATE.json` 与 `REPORT_before_single_view_correction.md` 仅保留推导轨迹，**不可据此部署或提高观察次数**。本轮有效候选是 `candidate_one_view/`。

## 2. 两项仿真修复是否影响本次首步

三份正式文件、批准候选、11/20 a02 落地后哈希全部吻合：

| 文件 | 当前正式 SHA256 |
|---|---|
| unknown_tabletop_perception.py | `e24ce1cf27fbcdfeda17131f7ec804007368c91321e67d7be4b08cb089a5c858` |
| contact_linear_compensation.py | `da3145a6034e1fd5e74e0002bb78a6d9972af2a047112da6545dea9b961703f1` |
| contact_geometry_baseline.py | `2ec69cd34c21ee12b84f110adf8851775fd197aa717738322ced1c333b314a67` |

**缺省 RGB 遮罩：** 相对落地前备份只增加两行，在补视测量 `executing` 回调冻结运动前源帧时，把 `None` 规范为全真 RGB 有效区。它不是初始分割或深度生成代码，也不能说仅在到位后调用。本轮 request730 与启动绑定都具有显式整流有效区，摘要 `0248eb3205b79a4700e98b9326f3d6e52f8073b65f211edaf769e1c873ea57af`，此分支不适用。显式无效区和独立深度判据不变。无整流输入中，它确实可能让后续可测面证据可用，不能推广为所有场景行为完全不变。

**控制器静止参考：** 唯一功能调用位于 contact_linear_compensation.py:472/482，分别用于接近/下降轨迹 physical/wire 域的连续几何验证。只有进入 contact_execution/APPROACH_TARGET，才走 `/supervisor/move_contact_approach` 或 `/supervisor/move_contact_grasp_pose`。最近失败没有调用 `/grasp/start`，尚未到这段。本修复没有参与当前初始观察方向计算；未来仍可能因静止参考缺失、过期或不匹配而正常拒绝，不代表后段已实机验证。

详细补丁来源、实际差异、调用行与同轮日志：`simulation_fix_mask_impact.md/json`、`simulation_fix_controller_impact.md/json`。这些结论不是仅凭测试通过得出；但本轮也没有补采历史进程内逐模块字节或逐函数跟踪，不能将磁盘哈希冒称全部历史内存加载证明。

## 3. 当前直接阻塞及历史能推进的区别

失败录制为 SSD `grasp_records/20261124T124118.317562Z_061f2a584bee447da09385055809b3ee`。request730 审计 `keyframes_audits/835cb8c93f01846323341887466fbd78547dd327b031b77fb91f6a1b39e4320d.json` 保留 request716 的缺面测量，两者原始时间戳未混写。

- 两侧都已有足够点数，但独立高度跨度仅约 0.400–0.617 mm / 1.709–1.742 mm，均低于同源 3 mm 视觉不确定度，没有共同接触高度。
- 原逻辑只在点数不足或高度近零时允许首次探索；有很多点但高度仍不可分辨时，薄层反被用作后续收益上限，导致 IK 前所有方向排除。
- 原始目标掩码有 8,537 个有效深度点，均在当前平面上方约15–22 mm，5–15 mm为零。不是后续筛点单独制造的缺面；单帧不能确定视角、遮挡、材质、深度档位或硬件各自贡献。

11/3 与 11/4 的同轮原件证明实际补视、新观测及重新规划；初始已有侧面高度约6.687 / 10.950 mm。11/24 较早的 `20261124T113348...b5428a5` 也完成36.885秒真实补视轨迹，初始已有侧面约10.158mm，后来测量资格超时。它们均不是完整抓取成功。同日手眼和输入不同，不当作严格单变量对照。逐轮动作/来源证据见 `history_comparison.md/json`。

## 4. 保持最多一次的候选与实测验证

候选只修未分辨测量的分类边界：两侧都有点但高度均不超过同源分辨能力时，允许使用原有的一次补视额度做首次探索。仍核对初始状态、源身份、实际会话配置与测量摘要；不改变测量值、不推断已得到共同接触面、不增加第二次补视。任一侧已可分辨则继续原高度上限，GEN58 的已知乐观误报仍拒绝。

新观测之后沿用原真实配准、盒形或实测接触判据、完整路径与执行检查。原新体素增益用于覆盖证据及再补视判据；不能误称“至少3新体素”是所有接触执行的统一硬门。本候选没有改这些后续规则。

| 验证 | 实际结果 | SSD 子路径 |
|---|---|---|
| 原失败输入、原规则、max=1 | 0方向、0端点 | `search_replay_one_view_a01/original.json` |
| 同输入、隔离候选、max=1 | 3方向中尝试2，4端点，0.321501秒 | `search_replay_one_view_a01/candidate.json` |
| 同一候选的定向组合回归 | 640通过、2跳过，退出0，pytest7.84秒 | `one_view_tests_a02/` |
| 原max=1次数边界 | 首次后view_index=1禁止再申请补视，配置不变 | 组合回归中新用例 `test_one_view_proof_does_not_change_config_or_grant_second_view` |

两项跳过因为缺 GEN28/GEN13 封存输入，不算通过。a01 离线收集因缺少源码包搜索路径退出2；只显式设置现有 ROS_PACKAGE_PATH 后另存 a02，没有改生产源码或补装依赖。测试候选实际加载路径已记录，网络/设备/子进程守卫未触发。原先预算3的测试和重放完整保留，但不是本次单次配置的验收依据。

四个结果仅通过原端点检查，**未经过完整 MoveIt/连续整臂路径验证，未采新视角、未执行抓取**。夹爪七字段与同一启动链两份前序真实审计一致，失败request730当刻完整参数树缺失的边界仍保留。

## 5. 保存与下一步边界

源代码候选、回归脚本、差异位于 `/home/zhuyupei/alicia_wa_full/.runtime/bilateral_view_recovery_20261125t015448z`；实验记录根为 `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/bilateral_view_recovery_20261125t015448z`。最终候选清单和独立复核另存，不覆盖早期结论及失败原件。

正式源码、参数和暂存区保持本轮开始时状态，两项已批准仿真修复未回退。现场后段尚未验证，不能因离线恢复候选而宣称任务成功；候选加载与一次新的实物尝试是后续动作，未由本回执执行。

最终清单为 `FINAL_SINGLE_VIEW_CANDIDATE.json`；补丁 `single_observation_unresolved_side_final.patch` 的 SHA256 为 `f276dcbbc5ef4307ef98abf74f1cfde5603d2d2506169ed1fa752ec5680afb89`。该补丁在独立临时基线上实际应用后，五份文件 SHA256 均与已测试候选完全吻合。独立审查见 `one_view_candidate_review.md/json`；本轮结束再次核对六份正式关联源码、原未提交 tracked diff 及暂存区均与开工记录一致。
