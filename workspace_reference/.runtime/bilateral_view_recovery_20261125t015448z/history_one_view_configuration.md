# 10—11 月最多一次补视配置核对

记录时间：2026-11-25T02:23:39.806104+00:00

**结论：用户记忆与已查证据一致。2026-10-16 起选择的是“初始足够则直接抓取，不足时同一任务最多补视一次”。GEN58 延续该选择，11 月实际启动也加载 1。不能把通用默认 3 当作应恢复值，也不能为当前隔离候选把上限提高到 2。**

本轮仅只读项目文档/源码/归档及 SSD 原日志，并新增本说明和 JSON；未访问 SanStand，未测试、连接 ROS 或设备、改源码参数、部署或动作。

## 时间线及证据层级

| 时段 | 查到的选择 | 证据及边界 |
|---|---|---|
| 10/2 | 最多三次，信息足够可直接抓取 | S01:5,12；早期方案，已被后续选择覆盖 |
| 10/11 | 最多两次 | S02:7 记录启动覆盖为 2；未读取其 SanStand 原件 |
| 10/16 | 最多一次，暂缓第二精度补视 | S03:13,15,40,77；S05 同期本地归档 manifest 记录用户优先一次补视；原始聊天回执未独立定位 |
| GEN58 / 10/21–22 | 仍最多一次 | S04:37 明示；发布 manifest 在 S04:13（不是 15） |
| 10/30、11/3–4、11/21–24 | 实际启动 max=1、session v2、unknown/observe_return | 下表 11 份 core 原日志；r27/r28/r29另有参数读回 |

S03:13 原文：
> 2026-10-16 用户要求优先稳定一次补视到抓取执行的交接。当前视角有充分证据、开口合适且路径可行时，`observe_return` 直接进入原接触计划执行流程；只有关键接触面或尺寸证据缺失时才进行一次补视。补视之后继续使用同一套接触规划、计划冻结、接近和闭爪流程。

S03:40 原文：
> `src/alicia_grasp_modes/config/minimal_observation_chain.yaml` 只把现有观察次数配置设为 1。配置须在任务空闲时加载至 `/grasp`，纳入部署配置快照并读回核验。源码文件存在不代表运行参数已改变。恢复多次观察必须作为后续独立验证，不自动恢复。

S05 `reason` 原文：
> User prioritizes one observation and unified task-owned end-to-end handoff; defer unfinished GEN34 second precision view.

这三处分别是项目操作文档和同期归档说明，不能冒充重新取得的用户原始聊天全文。

## 同启动实例实际参数

以下 11 份 core.log 均明确打印 `max_observations=1`、`session_version=2`、`initial_mode=unknown`、`initial_strategy=observe_return`，并打印 `return_to_origin=False`、`session_timeout_sec=1200.0`、`requalification_timeout_sec=6.0`。这属于该次启动参数证据；并非本轮实时 getParam。

| SSD ros_log 子目录 | 原日志引用 | 实际预算/模式 | 另有 max=1 读回 |
|---|---|---|---|
| `full_latest_r24_resume_20261030T055927Z` | S11:236,240,439,440 | 1 / v2 / unknown / observe_return | 本表未取得独立读回 |
| `full_latest_r26_manual_20261102_r1` | S12:236,240,439,440 | 1 / v2 / unknown / observe_return | 本表未取得独立读回 |
| `full_latest_r27_timing_manual_20261103_r1` | S16:236,240,439,440 | 1 / v2 / unknown / observe_return | S19 = 1 |
| `full_latest_r28_static_contract_manual_20261104_r1` | S20:236,240,439,440 | 1 / v2 / unknown / observe_return | S23 = 1 |
| `full_latest_r29_contact_wire_manual_20261104_r1` | S24:236,240,439,440 | 1 / v2 / unknown / observe_return | S27 = 1 |
| `full_latest_gen36_direct_20261121t074706z` | S28:236,240,439,440 | 1 / v2 / unknown / observe_return | 本表未取得独立读回 |
| `full_latest_gen36_direct_20261122t02231795343025z` | S29:236,240,439,440 | 1 / v2 / unknown / observe_return | 本表未取得独立读回 |
| `full_latest_gen36_board_resume_20261122t071026z` | S30:236,240,439,440 | 1 / v2 / unknown / observe_return | 本表未取得独立读回 |
| `full_latest_gen36_parameter_review_restart_20261123t030010160356z` | S31:236,240,439,440 | 1 / v2 / unknown / observe_return | 本表未取得独立读回 |
| `full_latest_gen36_handeye_resume_20261124t020357506458z` | S32:236,240,439,440 | 1 / v2 / unknown / observe_return | 本表未取得独立读回 |
| `full_latest_gen36_aligned_restart_20261124t103541638200z` | S33:236,240,439,440 | 1 / v2 / unknown / observe_return | 本表未取得独立读回 |

r26/r27/r28/r29 的 `startup_configuration.json` 都绑定 Gen36 命名的入口和同一 single-observation launch（SHA256 `b3548567d4ae69e4b8dabe4db7ce5a0f316cd2d469e2bd42157d10ed9e201727`）。该配置快照本身 `parameters_uploaded=false`，不能单凭它宣称参数生效；上表 core 原日志及相应 acceptance 读回提供另一层证据。目录日期与 UTC 启动时间可能跨日，实际 `started_ns` 及 UTC 换算见 JSON。

## 默认、覆盖、精度补视与计数

- S08 通用 YAML 的 max=3、S09 代码缺省值 3 只是未提供配置时的默认。S06:3 显式加载 S07 的 max=1；不能按通用默认推翻用户已选的单次配置。
- S09:1272–1281 从实际配置构造 v2 会话 `max_observations`，首个补视记为 `view_index=1`；:1399 用同会话预算拒绝超出次数。v2 本身不等于多次补视。
- S10:906–941 区分尺寸精度原因和接触面缺证原因，但都进入原观察流程。S03:192 记录一个初始形状已 qualified、因精度/开口需要补视的真实轮次；仍明确最多一次。第二精度补视 GEN34 已归档暂缓，不能认为它另有免费次数。
- 同站重采、三帧新观测和 voxel 的多个 source index 都不等于多次移动补视；不能从这些数字推出允许两次或三次。
- Gen36 是保留的启动入口名称。它并不证明全部业务模块仍停在 Gen36，也不独自证明 Gen58/59 模块均在使用；需要源文件清单逐项核对。这次 max=1 本身有明确意图和连续实载证据。

## 对当前修复的约束

当前隔离 bilateral-first 候选要求 max_observations>=2；它的离线结果不能作为“最多补视一次”的解决结果。保持候选未部署，不提高正式观察上限来适配它。应在单次观察内判断是否存在能补齐缺失证据的视角；若不能证实，不把预计单侧增益当成双侧接触已经足够。历史补视曾完成运动/新感知，但所有本批已对照完整轮次仍失败，不能拼接成抓取通过。

## 尚未取得的证据

- 未在本轮限定资料中找到 10/16 的用户聊天原件或部署回执原件；已有项目操作文档及同日本地归档 manifest 相互支持。没有读取它们引用的 SanStand 路径。
- 本次不查询活动 ROS；不能把历史启动值写成现在某个活动进程的已读回值。
- 这些材料解释单次策略的来源和实际加载；没有证明当前目标在一次新视角内一定可补齐所需证据。

## 证据路径与 SHA256

逐行引用和所选 JSON 字段保存在同目录 `history_one_view_configuration.json`。

- **S01** `/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/docs/operations/2026-10-02-information-driven-observation.md`
  - SHA256 `6379b75794df1298ea221e173ca126092f7298e336a6bb7c945f856f49d55533`
  - project operation/deployment document; quoted historical result is not newly executed
- **S02** `/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/docs/operations/2026-10-11-frozen-grasp-acceptance.md`
  - SHA256 `1f7f8d6604998c3c2d69e746862616b049b99e00b38ada885c11009e36352d4a`
  - project operation/deployment document; quoted historical result is not newly executed
- **S03** `/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/docs/operations/2026-10-16-minimal-observation-chain.md`
  - SHA256 `761f81e947e342625493a97277c8d90547a519b4939cf0f95a5ba3444465f477`
  - project operation/deployment document; quoted historical result is not newly executed
- **S04** `/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/docs/verification/2026-10-21-gen58-real-handoff.md`
  - SHA256 `26abd02327270e76a6a6416bc8457114bfcd6f9c4aff198cbb52c177632eb9f0`
  - project operation/deployment document; quoted historical result is not newly executed
- **S05** `/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime/gen34_deferred_second_view_20261016/manifest.json`
  - SHA256 `5d42a0e86a0371a8db7ca4ee3eb5cba8d1c7e54b75f33e98387bc6f085a35ad2`
  - contemporaneous local archive manifest, not original user chat
- **S06** `/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime/full_latest_gen36_single_observation_20261016.launch`
  - SHA256 `b3548567d4ae69e4b8dabe4db7ce5a0f316cd2d469e2bd42157d10ed9e201727`
  - current launch source; ordering is static evidence
- **S07** `/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_grasp_modes/config/minimal_observation_chain.yaml`
  - SHA256 `8887d1facd77d789e0180ef97b84db4735375b9fbc186730fb57361b8ce21e2d`
  - current explicit user-selected overlay
- **S08** `/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_flexible_grasp_supervisor/config/grasp_params.yaml`
  - SHA256 `2b340b56b3bf6da963495af253144e4874a0073856e639cd7d20206678b5068a`
  - current generic source defaults, not effective launch value
- **S09** `/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_task.py`
  - SHA256 `686c2ff5d8f9e52ce09fc81729eb4a79d9d7f329a3ded3a29375313fe337ea2e`
  - current unchanged source budget flow
- **S10** `/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_remote.py`
  - SHA256 `caa3df47ea151dcd992f7a8148d29dbacff6929ae510fa7eb54286d5c7292465`
  - current unchanged initial precision and measured-view trigger routing
- **S11** `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_r24_resume_20261030T055927Z/core.log`
  - SHA256 `fca1170d9926d268155622f091669eec273b2a67e3e6eb9bc73a7f9efacff647`
  - same startup roslaunch parameter summary, not a current live parameter read
- **S12** `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_r26_manual_20261102_r1/core.log`
  - SHA256 `9f060c9ffb498d87fc16380bcf44b13a2df3b65d10f8f40e0bc5d310d7f8296d`
  - same startup roslaunch parameter summary, not a current live parameter read
- **S13** `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_r26_manual_20261102_r1/startup_configuration.json`
  - SHA256 `31ce0425fdd8d76d6bddab7f20f96349161538ebdb24bd119ead17c35d4623e6`
  - archived launch resolver output; parameters_uploaded=false, supported separately by core log and acceptance
- **S14** `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_r26_manual_20261102_r1/startup.json`
  - SHA256 `6eaa253d375628176aa3848ccff8daf99350024c9071d8c1c608265ea7eaef1a`
  - same startup timestamp
- **S15** `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_r26_manual_20261102_r1/acceptance/result.json`
  - SHA256 `cc9c720af2f8811e8f8ceedf14a1fc68290710bf5470abc38d51876048f26cd2`
  - archived startup acceptance; max-observation readback present only if explicitly selected here
- **S16** `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_r27_timing_manual_20261103_r1/core.log`
  - SHA256 `fd898acd0dc2df71411a546109da1c807382403dbbe7655eaf4d213bdf170cb2`
  - same startup roslaunch parameter summary, not a current live parameter read
- **S17** `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_r27_timing_manual_20261103_r1/startup_configuration.json`
  - SHA256 `a9781871a3028ebf3291e8fe1b8055cdc672815813c798848688872489856edb`
  - archived launch resolver output; parameters_uploaded=false, supported separately by core log and acceptance
- **S18** `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_r27_timing_manual_20261103_r1/startup.json`
  - SHA256 `984cdc5c8c5d6fa763be1ad18b238be1753dbd4472de0d8dd00a97b8f402d623`
  - same startup timestamp
- **S19** `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_r27_timing_manual_20261103_r1/acceptance/result.json`
  - SHA256 `195f73581b44ef2ece9c27bc46c563a272226fc8f159fbc50d1767a6297dce94`
  - archived startup acceptance; max-observation readback present only if explicitly selected here
- **S20** `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_r28_static_contract_manual_20261104_r1/core.log`
  - SHA256 `2452de5e82f792ccdb2f20cc3e301554faec188d87d12bf3a4b7642bd9863558`
  - same startup roslaunch parameter summary, not a current live parameter read
- **S21** `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_r28_static_contract_manual_20261104_r1/startup_configuration.json`
  - SHA256 `11571e4fef046361fd810ec3ec06f07187c70a6a999df7292917adfb65c2c9f9`
  - archived launch resolver output; parameters_uploaded=false, supported separately by core log and acceptance
- **S22** `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_r28_static_contract_manual_20261104_r1/startup.json`
  - SHA256 `152d415c0658871459214cc8395e1ebc0719e7318e04a4f243bf4e1eb2f71a3e`
  - same startup timestamp
- **S23** `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_r28_static_contract_manual_20261104_r1/acceptance/result.json`
  - SHA256 `be5727276472b69871761a5ff0b5f8fddcd8716ed7a9a360569d6f1dea0fc5eb`
  - archived startup acceptance; max-observation readback present only if explicitly selected here
- **S24** `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_r29_contact_wire_manual_20261104_r1/core.log`
  - SHA256 `3ddf9681cda799e16cd2edc29278afcbee4805e7a30b088464e2dafc6f5a852d`
  - same startup roslaunch parameter summary, not a current live parameter read
- **S25** `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_r29_contact_wire_manual_20261104_r1/startup_configuration.json`
  - SHA256 `f68c99307b9bc289e49f1ffa67e43172fd619537321adaf7762a88ac2835ea23`
  - archived launch resolver output; parameters_uploaded=false, supported separately by core log and acceptance
- **S26** `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_r29_contact_wire_manual_20261104_r1/startup.json`
  - SHA256 `c96211bba20b3fd32660f9b9a88d831194c7924d6c0ccd1e40e76a7ae2d166ac`
  - same startup timestamp
- **S27** `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_r29_contact_wire_manual_20261104_r1/acceptance_r2/result.json`
  - SHA256 `27181627051b2a9c4190189afb75ac8fefbbf13624366e38bca1a69f7fdb3d88`
  - archived startup acceptance; max-observation readback present only if explicitly selected here
- **S28** `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_gen36_direct_20261121t074706z/core.log`
  - SHA256 `3f51f830da957a051e467514331c3c8e6298a5267180f00c764ca6b7fffdfa3c`
  - same startup roslaunch parameter summary, not a current live parameter read
- **S29** `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_gen36_direct_20261122t02231795343025z/core.log`
  - SHA256 `f4cdcf8cddd14717e6474f85cad6b1be7eb346bcf4a344c55cfe05f7a668ffe0`
  - same startup roslaunch parameter summary, not a current live parameter read
- **S30** `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_gen36_board_resume_20261122t071026z/core.log`
  - SHA256 `2a5754efca51afb7472f5aa969b9947c41559e47cda4b1b38c022179aaa8eec6`
  - same startup roslaunch parameter summary, not a current live parameter read
- **S31** `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_gen36_parameter_review_restart_20261123t030010160356z/core.log`
  - SHA256 `73682ca48ce8a03888b41389716016dd30c12ab79b146199e7dee0ea86ead2b2`
  - same startup roslaunch parameter summary, not a current live parameter read
- **S32** `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_gen36_handeye_resume_20261124t020357506458z/core.log`
  - SHA256 `208efad3d7181ca9edb537900fb9a46a476234b95cd6001a210b175cb9731264`
  - same startup roslaunch parameter summary, not a current live parameter read
- **S33** `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/full_latest_gen36_aligned_restart_20261124t103541638200z/core.log`
  - SHA256 `8536b3d25c33ba55ea88d767078f7416fc6641a4740feb1a9231a569ede21b65`
  - same startup roslaunch parameter summary, not a current live parameter read
- **S34** `/home/zhuyupei/alicia_wa_full/.runtime/bilateral_view_recovery_20261125t015448z/history_comparison.json`
  - SHA256 `f9ca8f29306b84bf544f4174fab5988ff690f952c52efe8523f225bbfe5e98fa`
  - earlier bounded read-only raw grasp audit comparison; all cited complete attempts failed
