# None 遮罩移植对当前首次补视失败的只读影响核对

结论：现有源码与同轮原件不支持把此次“首次补视无候选”归因于 `None` 遮罩修复。正式文件仍逐字节等于已批准候选；新增分支仅在无整流有效区契约时生效，而本轮源帧具有明确的整流有效区遮罩。当前任务在预览阶段结束，没有调用抓取服务。未进行回放、测试或设备操作。

## 字节、来源与实际改动

| 项 | SHA256 | 证据 |
|---|---|---|
| formal | `e24ce1cf27fbcdfeda17131f7ec804007368c91321e67d7be4b08cb089a5c858` | `/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_grasp_modes/scripts/unknown_tabletop_perception.py` |
| approved_candidate | `e24ce1cf27fbcdfeda17131f7ec804007368c91321e67d7be4b08cb089a5c858` | `/home/zhuyupei/alicia_wa_full/.worktrees/supplemental-observation-production-fixes-candidate/src/alicia_grasp_modes/scripts/unknown_tabletop_perception.py` |
| pre_landing_backup | `6f31da113c2c3920ff2955f80e4373d3e906b33aacbf6c008f9e961cdc7d4c1a` | `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/supplemental_observation_gen36_source_landing_20261120_a02/originals/src/alicia_grasp_modes/scripts/unknown_tabletop_perception.py` |
| archived_patch | `2678cb53fa7716b185dd7ba86f95c2a8e939b771549ff24f989e30e93cbc578c` | `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/supplemental_observation_production_port_offline_20261120_a01/baseline_and_patches/rgb_valid_none_caller.patch` |
| patch_source | `2678cb53fa7716b185dd7ba86f95c2a8e939b771549ff24f989e30e93cbc578c` | `/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime/simulation_resume_r1017/staging_resume_r1499/production_patch_readiness/rgb_valid_none_caller.patch` |
| landing_receipt | `9f98e96d5bfe214b0cc3d512ae96ebb71858b864004b6688769f29c33fe6c44d` | `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/supplemental_observation_gen36_source_landing_20261120_a02/landing_receipt.json` |

落地前原文件为 `6f31…`，成功回执为 a02；a01 保存的是写入前异常，不是部署成功记录。a02 回执记录分支 `fix/unknown-motion-timing-20260923`、HEAD `6c6c9146b78648c36d3ca6935cbb214023e85b56`；本轮未切换分支，也未改任何源码。原备份权限为 0600，正式文件为 0775；比较对象为文件字节。

实际差异仅两行：
```diff
--- pre_landing_backup/unknown_tabletop_perception.py
+++ formal/unknown_tabletop_perception.py
@@ -3455,6 +3455,8 @@
                     measured_face = None
                     valid = rectification_rgb_valid_mask(
                         rospy.get_param_cached('/camera'), reference['image_shape'])
+                    if valid is None:
+                        valid = np.ones(reference['image_shape'], dtype=bool)
                     if measured_source is not None:
                         try:
                             measured_face = freeze_measured_face(measured_source,
```

## 调用链与语义

- 正式 `unknown_tabletop_perception.py:3350–3371` 的 `_observation_measurement_request_cb()` 只有 `state=executing` 路径进入本修改；3415–3420 明确冻结运动前已经获取的源观测。它可用于第一站源帧冻结，不应表述为“只在补视到位后调用”。普通初始感知/侧面高度测量不从这里生成。
- `observe_return_task.py:511–528` 以已建立会话/计划生成 `executing` 请求，443–448 发布并等待参与方回执。正式 `mode_aware_grasp_runner.py:424–437` 在无合格预览时退出；真正 `/grasp/start` 调用位于466–468，位于预览与执行授权核对之后。
- `rgbd_rectification.py:195–224`：只有没有整流契约才返回 `None`；声明已整流却缺契约会抛错，完整契约则解码显式有效区。故新增 all-true 只规范化“未提供整流遮罩”的旧接口语义；既有显式无效区不被覆盖。
- `observation_appearance.py:31–40` 原本已将 `None` 解释为全真 RGB 有效区；`observation_measured_face.py:110–121` 却要求布尔矩阵。因此补丁使两个同源调用边界一致。原深度 `isfinite/min/max` 与前景高度检查仍在130–132，未填洞、未改目标分割、未改深度门限。
- 原逻辑捕获 `MeasuredFaceUnavailable` 后继续全物体外观路径（perception3468–3473）；无整流输入中，新补丁可使额外的 measured-face 证据可用，这是可能改变后续配准判定的范围，不等于改变本轮初始 side span。

## 本轮原始记录对账

- 记录：`20261124T124118.317562Z_061f2a584bee447da09385055809b3ee`；request730 snapshot `1795524290503631591`；触发证据 request716 snapshot `1795524281099188566`。原件明确保留 source-refresh 关联；未把两者错误当成同一帧。
- 当前绑定与 request730 captured_audit 的显式 RGB-valid 摘要均为 `0248eb3205b79a4700e98b9326f3d6e52f8073b65f211edaf769e1c873ea57af`；整流已开启，输出653×489，契约记录3641个未观察的RGB像素。新增 `valid is None` 条件与该绑定不相符。
- request730 raw depth SHA256：`f91e3c2401ca5f845dcc909f3b9df2f547faaec198808ce4e7270918a70d725e`。该文件的 `observe_return.measured_missing_sides` 为触发证据原值，三方向正侧高度分别为 1.741662, 1.709294, 1.738854 mm，负侧为 0.617466, 0.573300, 0.400346 mm；两侧均有99点以上。
- 80条端点拒绝按代码统计为 `{"OBSERVATION_TILT_SIDE_EVIDENCE_INSUFFICIENT": 5, "OBSERVE_RETURN_MISSING_SIDE_NOT_EXPOSED": 73, "OBSERVE_RETURN_VIEW_BASELINE_INSUFFICIENT": 2}`；joint search `available_directions=0`，有效信息增益门限 `0.003 m`。`observe_return_visual.py:348–368` 对已有足量正跨度的对侧保留高度cap；429–436 用cap计算新曝光与增益。这条可见的拒绝链不调用本次两行补丁。
- `runner.log:186` 为 `PREVIEW_WAIT_EXPIRED`；独立终态回执记录 `grasp_service_called=false`、`arm_motion_submitted=false`、下降/闭合/抬升均未执行、原始退出码3。不是“完成补视后因None失败”。

## 直接、间接与未核实

| 类别 | 判断 |
|---|---|
| 直接影响当前侧高/首次候选 | 无源码数据流支持；原深度、目标遮罩、侧高公式、cap和3 mm门限未被该补丁修改；本轮显式RGB有效区保留。 |
| 一般间接影响 | 无整流None输入时，源冻结可新增可测平面外观证据，影响以后跨视角证实。保留缺证拒绝和独立深度判据。 |
| 尚未核实 | 未采集逐函数调用计数或进程内字节证明；未执行前后代码反事实重放。不能把磁盘一致说成新做了运行实例证明，也不能据此宣称已找到物理侧高变薄的唯一根因。 |

无需为此次首次无候选回退该修复。若另行需要反事实证据，可用同一归档RGB/原深度/原物体遮罩/显式有效区，离线比较两版caller的有效区与冻结结果；本轮仅提出，没有运行。

## 关键原件索引

- runtime_binding: `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/manual_reference_cleanup_fix_20261124t123254066042z_7ec188/current_runtime_binding.json` — SHA256 `62b3d9d4adba8a83f37dc9284da77bb2a5015e64a3ef67c7d85624e17b5ba84d`
- attempt_terminal: `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/manual_reference_cleanup_fix_20261124t123254066042z_7ec188/attempt_terminal.json` — SHA256 `1bf3ee290f89be6c2176b42da87d34605b9bcf870963b2c7ec73f91e8b1ae432`
- runner_log: `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/grasp_records/20261124T124118.317562Z_061f2a584bee447da09385055809b3ee/runner.log` — SHA256 `a7e445f7d45c0315c50f532c819e2831aa16b60de82ae4601f051f8ea3d7a475`
- audit730: `/home/zhuyupei/ssd_data/实验记录/Robot-Controller/grasp_records/20261124T124118.317562Z_061f2a584bee447da09385055809b3ee/keyframes_audits/835cb8c93f01846323341887466fbd78547dd327b031b77fb91f6a1b39e4320d.json` — SHA256 `835cb8c93f01846323341887466fbd78547dd327b031b77fb91f6a1b39e4320d`
- rectification_module: `/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/vision/rgbd_rectification.py` — SHA256 `207fee3da71fe4be190a81fa83a23eaae9ac91c22014287ec4c8921b85c9ba33`
- measured_face_module: `/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_grasp_modes/src/alicia_grasp_modes/observation_measured_face.py` — SHA256 `d92f2a2128bdd8348e283cb5311ff23a09cc0d637ce17dd0022b3ca299a1f450`
- appearance_module: `/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_grasp_modes/src/alicia_grasp_modes/observation_appearance.py` — SHA256 `eab14c9e6634465e22b99004b7643b36041c7a87e98d7df1b42815e11ab07425`
- task_mixin: `/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_task.py` — SHA256 `686c2ff5d8f9e52ce09fc81729eb4a79d9d7f329a3ded3a29375313fe337ea2e`
- mode_runner: `/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_grasp_modes/scripts/mode_aware_grasp_runner.py` — SHA256 `1cc501062e02116faeef5bcabe23c5aa8ebfab53d29c9eac69bf49e0c80dd135`
- view_gain_module: `/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_visual.py` — SHA256 `8dc79f7059d81cd7eac2f2331e735bcee5a2736638d0dffe94fd2a7c2abcb9f3`

本报告仅新增本 Markdown 与对应 JSON；不改源码、配置、原始证据或候选，不运行测试/ROS/物理/设备/网络。
