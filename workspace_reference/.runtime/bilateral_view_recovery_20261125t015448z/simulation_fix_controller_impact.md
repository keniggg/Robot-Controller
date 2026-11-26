# 控制器静止参考移植对当前首步失败的影响（只读）

结论：这项已批准修复仍在正式源码中，当前两份文件与候选和批准 SHA256 完全一致。request730 的初始补视候选为零发生在上游的信息增益筛选；实际调用链尚未进入这项修复。未发现它导致当前“第一步走不了”的调用路径。它仍可能在后续下降/接近阶段按原条件拒绝无效静止参考，不能把本结论扩展成所有后续阶段都已验证。

## 字节和落地来源

|文件|落地前|批准候选、当前正式|
|---|---|---|
|contact_linear_compensation.py|a089903b5f107146286e91950496cb0ee72e03410118a26164e1aec649cd3df7|da3145a6034e1fd5e74e0002bb78a6d9972af2a047112da6545dea9b961703f1|
|contact_geometry_baseline.py|目标此前不存在|2ec69cd34c21ee12b84f110adf8851775fd197aa717738322ced1c333b314a67|

R1382 原补丁与封存副本均为 `58a77821194e984f30f140197199644bcb519b22c7f1daaf55a2452e81b90458`。落地回执来自 SSD `maintenance/supplemental_observation_gen36_source_landing_20261120_a02/landing_receipt.json`；原件备份在该目录 `originals/` 下。这两份文件没有发现批准版本之后的额外修改。正式工作树其他既有改动不在本项结论范围内。完整绝对路径、日志/源码实算哈希及落地前后实际 diff 均在同名 JSON。

## 调用路径

- `motion_gateway_node.py:63,96,208–211` 导入这项 mixin，并注册 `/supervisor/move_contact_approach` 和 `/supervisor/move_contact_grasp_pose`。
- `grasp_task_node.py:6601–6625` 仅在 contact_execution 的 APPROACH_TARGET 阶段、unknown_tabletop 且原补偿和端点检查启用时进入该路径；`6441–6453` 选择 pose index1/2 服务。
- `contact_linear_compensation.py:381–400` 先要求 `planning/moving linear 6D approach/grasp pose`；通过上下文和映射证据检查、规划笛卡尔路径和重定时后，才在472/482行调用新增helper，分别取physical/wire域静止参考。
- `contact_geometry_baseline.py:46–91` 保留所有权、模型/epoch、来源时效和完成控制器参考；零速度/加速度、域与源起点不符仍拒绝。mapped路径没有回退到轨迹首点。
- 当前初始补视走 `mode_aware_remote_grasp6d.py:919–924,1098–1106 → reachable_observation_views.py:318–322`，调用`missing_side_observation_span`，不是上述接触下降服务。顶层import本身不会执行geometry_baseline。

## 同日阶段对照

|记录|初始补视|真实阶段与终止|本修复是否到达|
|---|---|---|---|
|20261124T113348...b5428a5|request37/plan ef8e9ce783634664815c8d6e，PLAN_READY|runner确实调用/grasp/start；此前同原件bag只读取证得1条39点轨迹、状态3/error0，随后新视角测量资格超时|尚未到接触下降调用点；不是完整抓取通过|
|20261124T124118...061f2a5|request730，无plan，0个方向/0个候选|runner无GRASP_START_CALL；PREVIEW_WAIT_EXPIRED，退出码3|没有进入该服务路径|

request730保留对侧实测高度约1.742mm，而有效增益目标3mm。`observe_return_visual.py:348–368`将预测可用高度限于已有对侧高度，`reachable_observation_views.py:318–322`因此在方向入列前跳过。该证据直接解释零方向；它不涉及controller静止参考。request37对应对侧10.158mm、选中预测增益5.672mm。同日模型相同但手眼和输入不同，不能把两轮当作严格控制变量。

## 证据边界

本轮重新实算小文件/源码SHA并读已有结果，未重读bag、未执行pytest或优化器、未连接ROS或设备。历史bag动作细节引用本次工作已保存的 `history_comparison.json` 的只读取证，不宣称新测。归档节点绑定缺少历史内存加载模块的逐个SHA，故“当前正式字节匹配”与“历史每个进程加载字节完全已证实”分开。新的manual_reference_cleanup_fix属于其他改动，不能混称为本项R1382移植。
