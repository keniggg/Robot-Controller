# SIM-VT-COLLISION-ALIGN-01 MuJoCo 编译碰撞几何分析

**COMPILED_COLLISION_GEOMETRY = PASS（真实数组提取与精确网格图导出）。** 冻结 MuJoCo 3.2.3 模型按第 128 步、0.25600000000000017 s 的真实 qpos 和 mocap 读取，仅运行 `mj_kinematics`。几何输入逐项检查 SHA-256；新积分、调用 `mj_forward`、执行器目标或 `data.ctrl` 写入均为 0。

| 属性 | 编译后实际读取 |
|---|---|
| Link6 geom | 14：仅显示（group 1、contype 0、conaffinity 0）；15：参与碰撞（group 0、掩码 1/1）。两者 `geom_dataid=7`。 |
| mesh 数组 | `mesh_vertadr=188161`，`mesh_faceadr=355248`；8,870 个编译 float32 局部顶点、17,564 个表面三角面，面索引相对于该资产。 |
| 编译位移（m） | `mesh_pos = (−0.021582547070306483, −0.0003162973908812672, 0.033300505853712956)` |
| 编译姿态 | `mesh_quat` wxyz = `(0.010078655211929521, 0.5600664719017101, 0.004690824490832357, 0.828373082569859)`；两个 wrist geom 的编译 `geom_pos/geom_quat` 均等于这次 mesh 偏移。 |
| 资产尺度和参考 | `mesh_scale=(1,1,1)`；XML 未设非单位尺度、非零 refpos 或非恒等 refquat；不能把中心化后的顶点当成 Link6 局部坐标。 |
| 凸包图 | `mesh_graphadr=31481`，5,903 个整数，395 个支撑顶点、786 个凸包面、1,179 条边。每条无向边恰有两面，Euler 特征为 2；凸包面用的支撑顶点集合与引擎搜索使用的集合一致。 |

采用齐次记号，`T_A_B` 变换 B 坐标至 A。冻结 XML 的 `T_Link6_raw` 是恒等；编译的 `T_mesh` 由 `mesh_pos/quat` 给出。在这份模型上：

- `T_Link6_compiled = T_Link6_raw · T_mesh`，直接由 `m.geom_pos/quat` 读回。
- `T_W_compiled = T_W_Link6 · T_Link6_compiled`，直接以 `d.geom_xpos/xmat` 交叉核对，最大矩阵元素残差约 1.11×10⁻¹⁶。
- `p_Link6 = T_Link6_compiled p_compiled`；重复消除前的原 STL 面序未改变。逐面对齐重建的最大顶点残差 **6.929929 nm**；原位姿 `T_Link6_raw = T_Link6_compiled · inv(T_mesh)` 与恒等的元素差为约 1.11×10⁻¹⁶。前一数字给出对应三角曲面相同拓扑时的顶点误差包络：同重心权点的距离不超过这一最大顶点差。它不比较凸包和三角表面的包络差距，也不是新碰撞容差。

原理可从 [MuJoCo 3.2.3 网格中心化和姿态处理](https://github.com/google-deepmind/mujoco/blob/3.2.3/src/user/user_mesh.cc#L1163-L1409) 以及 [geom 位姿含编译偏移](https://github.com/google-deepmind/mujoco/blob/3.2.3/src/user/user_objects.cc#L2566-L2583) 核对。模型的 [凸包图构建](https://github.com/google-deepmind/mujoco/blob/3.2.3/src/user/user_mesh.cc#L1449-L1656) 将 Qhull 的支撑顶点、邻接和三角面装进 mesh_graph；[运行时凸形支撑](https://github.com/google-deepmind/mujoco/blob/3.2.3/src/engine/engine_collision_convex.c#L193-L292) 按这段图查找最远支撑点。冻结场景存在真实凸包图：图面中仅 220 个索引三角形与原编译表面具有相同三顶点，17,564 个表面三角形和 786 个引擎图面不能互换。

两个保存口径：

1. **原派生表面**：保留测量相机派生 STL。FCL 原生三角网如读取该资源，表示它自己的真实加载三角面；这不是 MuJoCo 的凸形支撑算法。
2. **实际编译凸包**：直接解码实际 `mesh_graph` 及 `mesh_vert`，不重建 Qhull、不拟合。NPZ 保留原 float32/整数数组、Link6 和世界坐标解码数组。OBJ 用 17 位有效数字记录该图面在 Link6 局部的坐标，独立文本读回验证 binary64 逐字节一致；若某加载器以 float32 导入，须另外记录其实际导入后的精度。OBJ 只是引擎凸包的表面描述，并不把 FCL 三角面处理变成 MuJoCo 碰撞算法。

见 [生成入口](../source/export_mujoco_collision_mesh.py)、[实际隔离运行回执](../runs/compiled_mujoco/isolation_result.json) 及 [编译结果与全部矩阵](../runs/compiled_mujoco/compiled_collision_receipt.json)。原始与编译顶点/面和凸包分别存为 [NPZ 数组](../runs/compiled_mujoco/compiled_mesh_arrays.npz) 与 [凸包 OBJ](../runs/compiled_mujoco/mujoco_compiled_collision_hull.obj)。隔离结果与独立复算的 NPZ 与 OBJ 字节一致。
