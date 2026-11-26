# 本轮 MoveIt/FCL 原生调用范围

`native_collision_align` 为独立只读 C++ 探针，使用 MoveIt 1.1.16 的 RobotModel、RobotState、PlanningScene 与原生 FCL allocator。源码不包含轨迹规划、运动命令、硬件或积分。

- `probe_observed_state`：只读实例化，回读真实八关节、机械范围及整个已加载的网格顶点/索引和碰撞变换。不调用 FCL。
- `check_observed_state`：仅接受冻结测量相机三角网分支。隔离启动、真实源态与模型哈希、当次场景和请求、两份资格证据、实际 URDF/SRDF/网格与短时合同均通过后才构建 PlanningScene。每个合同绑定一个输出路径，通过 O_EXCL 写入单次标记。过期、字段变化或标记已存在一律拒绝。
- 传给 `PlanningScene::checkCollision` 的是同一八关节实测 RobotState 和保留 SRDF 的 ACM；唯一新增允许对为 base_link ↔ observed_support。对原生全机器人检查，给出实际碰撞对、位置、法向和深度。联系人总量或每对预算达到上限时标记触顶，不能宣称已穷尽该对接触点。
- MoveIt 原生接口先用 padded 环境检查 robot–world，再检查 unpadded self；本轮额外逐链接确认 padding=0、scale=1。此 API 不做 world–world 碰撞，因此 carton 与台面的几何重叠/历史承托需另作来源说明。用原生 `distanceRobot` 和 `distanceSelf` 在同一固定状态报告各自全球最小距离；`checkCollision` 内部的 distance flag 会让后运行的自碰撞距离覆盖世界距离，故不使用。两个距离调用属于同一静态检查中的遥测，不是第二次场景碰撞试次。未报告正净距、占位 sentinel 或发生接触时不能赋值为“安全距离”。
- 通过检查也只是 MoveIt/FCL 三角表面表示下的静态结果。编译凸包、接触规则和数值表示差异不会因调用同一 CAD 来源自动消失。对原生碰撞或净距应保留原始返回，同时区分是否足以排除坐标不确定性。没有任何输出授予运动通过。

对应冻结主版本：[PlanningScene 检查函数](https://raw.githubusercontent.com/moveit/moveit/1.1.16/moveit_core/planning_scene/src/planning_scene.cpp)，[FCL 碰撞和距离实现](https://raw.githubusercontent.com/moveit/moveit/1.1.16/moveit_core/collision_detection_fcl/src/collision_env_fcl.cpp)。已构建二进制和当前库 SHA-256 见 `native_collision_align_build_receipt.json`。
