# Gen10 补视搜索取证

本轮已按 `unknown / observe_return` 触发补视，初始原因是 `BILATERAL_SURFACE_EVIDENCE_MISSING`。按本轮冻结的点云和原增益判据，三个缺侧方向均在关节空间求解前被数学筛除。现有记录支持“原规则下没有合格的视角候选”，无法证明机器人所有物理可达视角都无法补齐侧面。

## 同轮原件

- 运行 ID `20261124T124118.317562Z_061f2a584bee447da09385055809b3ee`，真实选择 `grasp_mode_selection.generation=10`，选择时间戳 `1795524081585838794`。审计外层的 `generation=11` 是内部流的代次。
- 冻结审计 request `730`，输入时间戳 `1795524290503631591`，目标 epoch `16`，跟踪 ID `g9-t16`。原件 SHA256 `835cb8c93f01846323341887466fbd78547dd327b031b77fb91f6a1b39e4320d`。 [封存审计](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/grasp_records/20261124T124118.317562Z_061f2a584bee447da09385055809b3ee/keyframes_audits/835cb8c93f01846323341887466fbd78547dd327b031b77fb91f6a1b39e4320d.json>)
- 在本次读取时核对的 126 份 Gen10 审计中，每份都有 80 个端点拒绝。每份分布都是 `73` 个缺侧可见增益不足、`5` 个倾转侧面证据不足、`2` 个平移基线不足。request 730 的 `observation_candidates=[]`、`observation_motion_performed=false`、`moveit_selection.checked_count=0`。未形成可提交的补视方案。

## 为什么关节空间搜索有 0 个方向

三条缺侧记录都使用两侧独立测量的高度跨度。负侧更弱，因此尝试补负侧。正侧的测量点数达到原要求的至少 12 点，但这些点只覆盖很薄的高度区间。整体物体估高约 21.897 mm，原算法用已保留正侧实际高度跨度限制本次新增负侧证据的可配对高度。

| 夹持角 | 负侧点数与跨度 | 正侧点数与可用跨度 | 方向前筛所需比例的下界 |
| --- | ---: | ---: | ---: |
| 41.775° | 116 点，0.617 mm | 133 点，1.742 mm | 1.8373 |
| 40° | 110 点，0.573 mm | 126 点，1.709 mm | 1.8721 |
| 35° | 99 点，0.400 mm | 121 点，1.739 mm | 1.8403 |

本轮预测目标 2.0 mm，视觉不确定度 3.0 mm，有效增益门限取两者最大值 3.0 mm。投影系数上界为 1，三个方向各自的新增侧面投影增益都不可能超过其正侧跨度。关节空间提案还需 0.2 mm 的筛选余量，即 `(原已有暴露 + 3.0 mm + 0.2 mm) / 正侧跨度 < 1`。原已有暴露非负，表中的比例用零值计算下界，三项仍均超过 1。因此报告中的 `available_directions=0`、`selected_direction_count=0`、`attempted_direction_count=0` 与原公式一致，约 1.61 ms 完成，没有尝试 SLSQP 或 MoveIt。

80 个预置视角在同一轮候选生成时，仅有包络、平移基线、倾转或信息增益结果。两条基线拒绝使用原 15 mm 门限。部分缺侧增益拒绝的包络已通过，说明包络通过无法补足冻结证据。负审计内层为 `UNKNOWN_OBSERVATION_NO_SAFE_VIEW`，外层为 `UNKNOWN_OBSERVATION_SEARCH_PENDING`，后者由原流程安排较新观测复核产生。启动器日志里的 `observe_return plan_id is invalid` 对应负审计的空计划 ID，未构成独立的规划数据损坏证据。

## 源码版本与计算位置

路径相对于 `/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade`。哈希为本次只读复算。

| 文件 | SHA256 | 对应位置 |
| --- | --- | --- |
| `src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_visual.py` | `8dc79f7059d81cd7eac2f2331e735bcee5a2736638d0dffe94fd2a7c2abcb9f3` | 348–366 行按对侧真实跨度设上界，371–379 和 429–449 行使用投影与独立方向增益判定 |
| `src/alicia_grasp_modes/src/alicia_grasp_modes/observation_information_uncertainty.py` | `9efd4fd3146ab1be8842aebebfa8575bafb047a8b3ca28cbaab3d004da2fa557` | 58–69 行取视觉不确定度与目标的最大值 |
| `src/alicia_grasp_modes/src/alicia_grasp_modes/reachable_observation_views.py` | `de5d7e2e4f4d51cda5ca0f47c30407f5db9d99498b04d6507752d503613ea01e` | 315–326 行计算方向比例并淘汰，348–359 行登记候选方向数 |
| `src/alicia_grasp_modes/scripts/mode_aware_remote_grasp6d.py` | `58cd5206e0e612a12a45a4df0127ca2664a7e7a959b722bb5ab61ab1dab6ddea` | 1363–1369 与 1412–1425 行核对 15 mm 基线及增益 |
| `src/alicia_grasp_modes/src/alicia_grasp_modes/silhouette_observation_planning.py` | `b919de95453d6ec5dca653f0a76be6aeb8dcc71c4db26bb174e796241c7ee7c8` | 1357–1360 行在没有候选时生成内层拒绝，1421–1434 行判断是否等待较新观测 |
| `src/alicia_grasp_modes/src/alicia_grasp_modes/observe_return_remote.py` | `caa3df47ea151dcd992f7a8148d29dbacff6929ae510fa7eb54286d5c7292465` | 148–187 与 190–216 行处理负审计与较新观测的身份绑定 |
| `src/alicia_grasp_modes/src/alicia_grasp_modes/runner_contract.py` | `ec187e2c39691d43c32e8250e755cf80ee5eafb2965122ce2d953c3d2ac09439` | 470–472 行拒绝空计划 ID |

仍缺证据判断如此窄的侧面是实际可见范围、深度缺测、表面提取还是二者共同导致。本次只读交叉核对原件和实现，未执行测试、ROS 状态查询、额外动作或参数改动。
