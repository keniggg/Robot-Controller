# SIM-VT-SUPPORT-01 跨引擎支撑碰撞差异

**几何来源和坐标核对通过，碰撞语义恢复停在情况 D。** 冻结 carton 初态在原 NativeMoveIt 中原样重现 `start_valid=false` 和 `valid=false`。原生独立接触探针的关节范围通过、碰撞标志为真，唯一报告对为 `base_link–observed_support`。五个原接触记录、工具变换和深度均复现，新增诊断探针保留原字段并读取了坐标与法向。 [原生精确复现](../plans/original_native_replay/exact_replay.json) · [原探针输出](../plans/contact_detail_replay/original_probe_result.json) · [坐标与法向](../plans/contact_detail_replay/contact_coordinates.json)

## 两套引擎实际判断的范围

| 项目 | 冻结 MuJoCo 3.2.3 | 原生 MoveIt 1.1.16 / FCL 0.6.1 |
|---|---|---|
| 基座与坐标 | 原基座 STL 的接触 geom 1 直接属于 `world`，显示 geom 0 独立。原模型拓扑和同一状态实际复算 | 源 URDF 的 `base_link` 碰撞原点和姿态为零，比例 1，padding 0。SRDF 固定 `world_joint`。原探针实测 `base_link` 到 planning frame 为单位变换 |
| 支撑几何 | `detected_support` 是 world 下的 mocap body，冻结初态平面点 (0,0,0)，法向 (0,0,1) | `Plane([0,0,1,0])` 及单位位姿，场景消息中的世界对象框架为 `base_link`。接触诊断中的相同物体命名为 `observed_support`。本轮平面偏置为 0，两个接口的平面偏置符号约定在此处一致 |
| 碰撞表示 | 源 STL 与 FCL 字节相同。编译后网格会重心化和旋转，重建顶点的最小符号距离为 −2.808 nm，直接 `mj_geomDistance` 返回 −1.284 nm | 原 FCL 工厂的双精度 `BVHModel<OBBRSS<double>>`，47,889 顶点、95,998 三角，原无限 Plane |
| 调度与允许矩阵 | 基座碰撞 geom 和支撑 plane 的 `contype/conaffinity` 都是 1/1。两者 `weldid=0`，由原 same-weld 过滤排除。XML 中唯一显式排除是 `world–Link1` | 原 ACM 对基座仅允许 Link1、Link2、Link3 配对，没有支撑对象条目或默认放行。FCL 提交 world 平面后正常检查基座 |
| 同状态输出 | 一次 `mj_forward` 只有 4 个 carton–支撑面零距离接触，法向从支撑指向目标 (0,0,1)。基座配对未调度，故无该对的原接触法向。单独的几何查询记录了负距离和证据点，未进入求解 | 五个基座–支撑接触记录，深度均为 0.149011609 nm，采样坐标均在 z=0。FCL 原顺序为基座→支撑，法向 (0,0,−1) |

MuJoCo 原过滤发生在候选刚体对层，和支撑面是否可与可动连杆或目标接触是两个问题。直接几何查询不替代正常调度。负深度结果不能从正常 MuJoCo 接触表中缺少该对而抹去。 [MuJoCo 3.2.3 刚体对过滤源码](https://github.com/google-deepmind/mujoco/blob/3.2.3/src/engine/engine_collision_driver.c#L135-L150) · [零步进几何复算](../results/support_geometry.json)

## 极小深度来自哪里

逐三角解码原 binary STL 得到最低 z 为 **−1.490116086078075×10⁻¹⁰ m**，与回执深度符号相反、大小逐值相等。最低层有 509 个不同顶点、614 个全在该层的三角形，885 个三角形严格跨过 z=0。原 float32 小端字节为 `0ad723af`，精确有理数可从几何 JSON 复算。最低层是一个极接近零的编码平面，连同固定姿态即可解释 FCL 读数。现有资料无法追溯导出前的基准面和运算误差，也无法把冻结几何中的负坐标判为设计上无穿透。

只对独立查询副本平移 Plane。−1.0 nm 与 −0.2 nm 返回有效，−0.1 nm、原 0 和 +1.0 nm 返回拒绝。该翻转与原 STL 最低层量级一致。保留原场景的 0 m，平移副本仅供诊断。 [原生敏感性回执](../plans/original_native_replay/plane_sensitivity.json) · [图及数值](../figures/figure_manifest.json) · [原场景与 ACM](../plans/original_native_replay/planning_scene_and_acm.json) · [运行库身份](../results/fcl_runtime_identity.json)
