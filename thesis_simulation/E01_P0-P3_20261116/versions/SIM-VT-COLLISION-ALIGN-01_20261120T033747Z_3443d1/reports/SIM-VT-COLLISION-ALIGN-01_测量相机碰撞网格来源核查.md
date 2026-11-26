# SIM-VT-COLLISION-ALIGN-01 测量相机碰撞网格来源核查

**SOURCE_GEOMETRY_IDENTITY = PASS。** SETTLE-03 冻结场景里，Link6 的 MuJoCo 碰撞 geom 15 使用 mesh 7 `Grasp_base`；它直接引用 `Grasp_base_measured_camera.STL`，SHA-256 `07e4d4e1438f859511e38f6978e03347dda50ef204312dd1e5cfb4220f8036e7`。原名义文件 `Grasp_base.STL` 的 SHA-256 为 `ac32d9d5aada7ef2d49a76fefa06fc0c5262567488192020260bbce6475cff48`。同一资产还供 Link6 的 geom 14 显示；它的 `contype=0, conaffinity=0`，geom 15 则为 `1,1`。不按文件名推断实际碰撞身份。

历史派生同时绑定了实际启动配置、以 `tool0 → camera_link` 表示的 eye-on-hand YAML、其配套 URDF 和原 CAD 注册回执。独立程序复核这四项实际文件的 SHA-256，并逐值核对启动参数与标定记录；启动配置的原 URDF 字符串也与配套模型字节一致。旧证据只是当次实际记录和测量安装派生，并非本轮对实体安装或相机碰撞重新测量。

| 检查 | 独立复算 |
|---|---|
| 原与派生网格 | 两个二进制 STL 各有 17,564 面；原 CAD 从原三角索引和顶点连边重建 7 个连接组件 |
| 改动范围 | 注册命中的组件 0、1，共 1,907 个不同顶点，覆盖 3,804 个面；其他 13,760 个完整 STL 面记录字节未动 |
| 派生算术 | 把旧回执中保存的刚体变换重新施加至选中顶点和法线，按原 float32 编码生成，结果与冻结测量版**逐字节相同** |
| 相机组件变化 | 归档安装方向变化约 29.9212°；逐面逐顶点对应的最大局部位置差 15.042756 mm（索引对应位移，不是 Hausdorff 距离） |
| 空间包络变化 | 名义版最小 x/z 为 −103.733175/−1.629566 mm；派生版为 −102.669746/−0.476719 mm。差异来自实际组件刚体变换，不是 STL 头或导出目录变化。 |

来源支撑的具体校准配置、注册和生成器哈希见 [来源复核](../collision_geometry/measured_camera_source_provenance.json)；所用独立复算入口见 [脚本](../source/audit_measured_camera_source.py)。该程序无模型状态写入，也不使用新增传感或仿真积分。
