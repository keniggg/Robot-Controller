# SIM-VT-COLLISION-ALIGN-01 MoveIt 研究碰撞模型生成

[测量相机研究 URDF](../models/research/observed_state_measured_camera_collision.urdf) 基于 STATE-BRIDGE-02 的只读模型。与该基线相比，仅替换 Grasp_base 的 **碰撞** STL URI。名义视觉网格仍引用 Grasp_base.STL；所有其他碰撞网格、Grasp_base 相对 Link6 的固定关节及其恒等变换、左右独立滑动关节、父子链、机械范围、原 SRDF 都原样保留。相对最初原生产模型，审计到的差异只有继承的左指单个 mimic 删除与这一个碰撞 URI 替换。没有用预筛结果调整几何，也没有更改原生产文件。

| 资产 | SHA-256 |
|---|---|
| 冻结原生产 URDF | 7812d6b69e854ed9f37b4e3cbd813ecd53dab3504065b2d04d287abc6fd852e0 |
| 继承的 observed_state_only.urdf | a3a127d285fcc527950fd609c8eff5d605b4a470d689d81c42a150296d2941e0 |
| 新研究 URDF | 9fd279d45fffdebc7314fa76a311290c0a7ffe29ff1abce3f020684389fa34ec |
| 名义视觉/旧碰撞 Grasp_base.STL | ac32d9d5aada7ef2d49a76fefa06fc0c5262567488192020260bbce6475cff48 |
| 新碰撞源 Grasp_base_measured_camera.STL | 07e4d4e1438f859511e38f6978e03347dda50ef204312dd1e5cfb4220f8036e7 |
| 原 SRDF | ac14d9a4de083d30444b3c8e762bc166a61382ec334ac455a93ac792ae6a42c2 |

研究模型采用 measured_camera_triangle_mesh：保持原始测量派生三角面和作者坐标。MuJoCo 编译阶段会改变内部 mesh 架构，因此此引用不被描述成原生 FCL 直接加载了 MuJoCo 编译凸包。编译器中心变换和凸包导出记录单独保存，静态与几何对照名义不混。此研究模型不用于轨迹规划、控制、夹爪动作或生产碰撞模型。

[构建与来源哈希](../audit/research_triangle_urdf_build.json) · [单行模型差异](../audit/observed_state_measured_camera_collision.diff) · [生成脚本](../source/build_measured_camera_urdf.py)。
