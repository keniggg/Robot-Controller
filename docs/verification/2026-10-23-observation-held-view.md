# 2026-10-23 观测修正沿用保持关节策略并约束视场

当前状态：r8 失败反馈已复现，修复完成，137 项定向验证通过，94 文件相关回归完成（3,096 通过、32 历史数据跳过，无失败），已加载。r9 主观测运动成功，但保持关节修正的预测端点未通过原视场门，未提交修正、未闭爪，恢复手动。后续重点已前移到[视角选择的到位误差范围](2026-10-23-observation-arrival-reserve.md)，尚无补充视角实物抓取成功证据。

## 现象与原因

r8 原记录为 `grasp_records/20261023T133606.819991Z_a9e156ed5e6046d6b4ee3143e9c66dec`。关节余量修复已使原先的限位拒绝点通过，主运动成功，但到位修正下发后 Joint2 目标误差 0.041417 rad，超过原 0.035 rad 范围，控制器 status=4/error=-5。本轮未闭爪，恢复手动，没有改写历史 failure。

封口记录的实际 SDK 命令与 accepted encoder 对比：修正指令计数为 `[-6,13,13,3,-2,8]`；到动作结果前，实测变化约为 `[-6,0,13,4,-4,6]`。Joint2 收到 +13 count 但实际未动，命令与测量差从 14 累积到 27 count。这是实际未响应证据，不是仅依据控制器超时推断。

普通未知物体预抓取已经启用 `unknown_pregrasp_held_axes_feedforward_enabled=true`，按原策略保持 Joint2/Joint5；观测修正却一直走全关节的名义路径加跟随偏差，未沿用同一策略。直接使用原位置导引可将本轮预测位置误差降至约 5.039 mm，但原图像边缘门拒绝，不能仅因位置变好就下发。

## 修复及边界

对当前明确启用的未知物体预抓取保持关节策略，观测修正使用相同的 32-count 剩余范围和有限整数导引。导引偏好取位置误差、姿态误差、图像边缘不足的无量纲最大值，促使同一候选同时满足原位姿与观测范围。没有新增动作重试或积分，没有扩大计数、姿态、位置、视场或跟随限额；未启用此策略的原分支保持。

候选产生后仍独立检查原固定目标、量化关节范围、视场、深度和有效 RGB。所有命令及预测实际路径继续原连续碰撞与支撑检查。整条定时曲线额外验证 Joint2/Joint5 留在初始 SDK 计数单元内，不能只检查首尾相等。任何失败不回退到驱动保持关节；原任务/epoch/源绑定、一次消耗、时限、手动撤销与新鲜实测响应保持。

本轮冻结条件下，导引给出 `[0,0,10,4,0,22]` count，预测位置 8.962 mm、姿态约 2.134°、最小图像边缘 26.496 px，满足现有 10 mm/5°及 24 px 门。该纯探查约 0.106 秒，265 次有限代价计算；没有完整路径或硬件响应证明，不能记为到位或实物成功。

## 验证与回溯

137 项定向检查全部通过，15.182 秒，两进程，无遗漏、重复、跳过或外部调用。覆盖本轮精确角度/几何/标定、不同物体尺度、原位置导引视场拒绝、有效 RGB 缺口、停滞/反向/保持轴异常运动/过期反馈、连续曲线保持轴中途越界、状态和策略变化、无合格导引不回退，以及原位姿和接触路径逻辑。

测试使用 `tests/fixtures/observation_held_view_20261023.{json,npz}`。角度和几何来自封口记录；测试中的新鲜反馈时钟明确为模拟包装，不能称为现场反馈。实际测量对比和两个离线探查保存在当日 `arrival_margin_repair_r1/supplemental_view_r8/feedback_diagnosis/`；源码前像、增量、版本和加载记录位于 `view_compensation_repair_r1/`，验证位于 `observation_held_focused_r1/` 及 `observation_held_full_r1/`。

继续使用 high_accuracy，saved_baseline 保持未启用。没有额外现场拍摄、温度查询、关节失能或驱动/上位机重启。

最终相关回归 124.114 秒，两个独立进程，3,128 项精确核对；32 项历史外部数据跳过，不能记为通过。没有外部调用，源码前后一致。仅空闲运动网关 129913 → 142277，由原 roslaunch 父进程重生；其他独立节点保持原实例，参数、关节静止、手动状态和远端 139523 的绑定健康均通过，未发运动或失能命令。加载后的只读实时跟随窗口最大差 8 count，仍在原 0.035 rad 范围内。

r9 原记录为 `grasp_records/20261023T135521.673650Z_1ac7642149c44e2f9176d514e593e05a`，generation 19，计划 `f0c99b9031d76240eebfefad`。主运动 42.237 秒，控制器成功；实际位置误差 17.945 mm、姿态 2.802°，仍在每关节原到位容差内。修正导引 ` [0,0,22,-4,0,-32]` 预测位置 9.184 mm，但目标图像边缘不足 24 px，因此未提交修正。机器结果 failure、手动恢复与 GUI 自身回执、静止反馈均已封口保留。规划 24.039 秒、任务准备 4.645 秒、活动任务 48.742 秒；实际任务资源样本保存在该轮 `actual_validation/task_resources_and_result.json`。

同一 32-count 范围内的离线联合求解可找到同时满足位姿和视场的端点，但没有路径及实际响应证明。用户指出贴边视角本身过于脆弱，修复重点改为选视角时覆盖现有控制器到位误差。联合补偿草稿未加载，存入 `view_joint_compensation_r1/proposed_not_deployed.py`；生产补偿源码仍保持下列已验证版本。

源码版本：

- `src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/pregrasp_feedforward.py`：`920c637fd3a2001f822a4f83f512c8b7691f79f43ea215dcc17803ac647ba5bf`。
- `src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/observation_endpoint_compensation.py`：`1b9de0f9704a5ae6fd38c8e210cce781a9228205518edd0e9175c1b1e68615cf`。
- `src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/observation_compensation_gateway.py`：`b9a436eef39fa738345ffac79461f08debff042f700c95c7433c81fa619cd66f`。
