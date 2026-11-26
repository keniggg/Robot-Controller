# SETTLE-03 后沉降状态交接与原生 FCL 准入

原 `research_carton_scene.check_initial` 是名义冷启动检查。它先要求 time=0、实测关节精确等于原控制参考、所有 qvel 精确为零，再检查控制/关节/开口及支撑接触。其 1 nm 条件只作用于目标—工作台体对；不用于原执行器作为所有运行接触的通用阈值。支撑子守卫只检查原碰撞分类结果及是否存在 `distance_m<=1e-9` 的目标支撑记录，本身不证明求解约束有效或存在向上承托力。SETTLE-01 的活动支撑记录已经展示超过 1 nm 的求解深度。这能说明冷启动谓词不能直接替代运行态资格；不能由过去的 34 ms 推断稳定末态的速度、接触深度或旧门具体拒绝码。

| 阶段 | 原生来源 | 资格与边界 |
|---|---|---|
| 冷启动 | SETTLE-01 的 `research_carton_scene.py:264–299`，`a_physics_worker.py:429–477` | 名义关节、参考控制和目标起点重新装载，原条件、原拒绝码保留。缺初始支撑只允许进入本任务的独立表征模式，其余拒绝码不转入积分。 |
| 物理表征 | SETTLE-01 `research_carton_settling.prepare`；P4 原 worker 单一拥有控制和 `mj_step` | 保持初始位置参考和原机器人保护；不得推进规划、观察、闭合和提起。阶段 A 的试验包络只用于限定模拟响应采集。 |
| 后沉降资格 | 新研究模块和冻结条件；原接触分类 `trajectory_component.motion_contact_failure` | 原意外碰撞分类原样调用；原分类中许可的目标—工作台体对，还须确认是精确目标和工作台两个 geom。实际活动约束、方向向上、非零分量、合法轮廓及连续稳定窗口缺一不可。资格只对这份冻结模型记录有效，不替代冷启动门、不修改碰撞或运行授权。 |
| 完整状态独立恢复 | 原 `a_dynamic_model.py:128` 的 `mjSTATE_INTEGRATION`、`MotionStage.restore` 的完整状态机制 | 在独立 worker 数据实例上使用官方接口。原 `MotionStage.restore` 会把时钟归零，只适用于新动作会话。审计路径不采用这一重基准，复核完整积分向量、经来源哈希核对的原时钟和最新连续窗口；`mj_forward` 重建当前接触并重新量测，保留 qpos/qvel/act/ctrl。该步骤不得积分或授权。 |
| FCL | FIXTURE-02 `source/moveit_native_core_fixture.cpp:57–100,128–187`、`source/fixed_fixture_expected.hpp` | C++ 匹配基座、台面身份，同时精确绑定 `diagnostic_target` 的全部 16 个变换值；世界物只留单一 ACM 修改 `base_link↔observed_support`，carton 未获豁免。沉降后不能用原 z=0.00625 m 或旧回执；该核心会在实际 FCL 查询前拒绝不同位姿（`FIXTURE_POSE_CHANGED`）。 |
| 静止保持准入 | FIXTURE-02 `research_fixed_fixture.py:92–151`；`a_physics_worker.py` 正式分支 | 原许可锁定名义起点、原开口及同一原生检查、规划、重定时回执，无从已经沉降状态直接进入的许可。新后沉降资格不足以签发运动。 |

若今后为实测末态出具真实 FCL 证据，应从已重验完整状态导出目标碰撞 geom 的 `geom_xpos/geom_xmat` 和模型尺寸；工作台、安装基础、原 URDF/SRDF、固定变换、身份与唯一允许对保持原约束。重新构建的研究 core 必须固定同一实际末态的世界几何和摘要，并保留错位、替换、非法请求和碰撞负对照。不可把 “carton 受支持” 用于排除任何机器人—carton、机器人—工作台碰撞。

还有一个必须对账的模型差异：原生 FCL 输入只设置 `right_finger_position_m`，URDF 的左指由严格 mimic 得到，而冻结 MuJoCo A 的等式是软约束，两个真实指位一般不保证严格镜像。若验收实测 `left+right` 不为零，用实测右指填入原 FCL 只代表投影后的状态。未获得两指实测状态的严格等价或有依据的保守误差包络之前，不能把该结果签作实际原生起点许可；不得把测得的左指强行改成镜像，也不能把 CAD 净开口、左右滑动关节差和右指指令混为一谈。另需明确 MoveIt 决定的是机器人/世界及自碰，而非两个世界物体之间的沉降穿透资格；后者仍按恢复后的 MuJoCo 接触独立评估。

若无稳定末态或重新计算不通过，到此停止。如果只独立恢复通过而 FCL/新规划/静止保持入口仍未建立，可报告所达阶段，不执行保持，不开展 T1–T6。

冻结原生 `check` 的返回只有有效性、碰撞状态及已碰对象对的接触深度；不提供无碰撞时的正净距。可复用入口为隔离进程中的 `simulation_validation.native_moveit.NativeMoveIt（build provenance, frozen parameter record, fresh native output, seed=20261119）`，发出 `operation=check`、实测 arm 起点、实测右指位、精确重绑定世界对象及仅诊断的固定安装 token。它必须配合由实测目标变换生成的研究头文件及 FIXTURE-02 `source/build_fixture_core.py` 的来源固定构建；不能将旧二进制与新目标/新 token 拼接使用。仅用原来的左右镜像状态时，结果只能称“映射状态的 FCL 诊断”。

若后续希望让这次原生检查覆盖实际双指状态，有两条待核验路径：一是以只读实例显式设置两侧实测滑块，验证设值后原 URDF 的几何变换与已恢复配置相符，同时严格保留原约束和 ACM；二是另行核验 MoveIt FCL 的机器人—世界及自碰两种最短净距（`distanceRobot(state,acm)`、`distanceSelf(state,acm)`），确保两者使用与碰撞分支一致的 padded/unpadded 环境和全部受保护对。只有两个正净距均严格大于左指变换偏差 `|q_left+q_right|` 与已验证数值误差上界之和，才能说明同一静态映射邻域不会产生新的碰撞。该计算不包络随时间的保持漂移，也不替代正式零位移规划或动态保护。

## 本轮实际执行结果

独立恢复保留原 0.256 s 时钟和完整积分向量，实际重新求解后承托及并行保护通过；原冷启动守卫拒绝，1 nm 支撑子条件另行实测不满足。用恢复态的原始右指 0.02500044422391421 m 和目标位姿向同一隔离原生二进制提交一次只读检查，未送旧场景令牌，也未裁剪。原始返回 **50mm aperture exceeded**，发生在实际场景碰撞检查之前。见[实际请求及回执](../runs/native_rejection/native_measured_state_rejection.json)。没有取得同恢复状态 FCL PASS、原生计划或静止保持资格；停止在此。
