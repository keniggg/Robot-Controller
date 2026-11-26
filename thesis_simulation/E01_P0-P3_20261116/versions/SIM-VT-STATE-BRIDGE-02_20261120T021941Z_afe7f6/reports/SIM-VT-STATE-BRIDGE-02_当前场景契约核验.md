# SIM-VT-STATE-BRIDGE-02 当前场景契约核验

**当前世界场景预校核通过；当前有效固定安装契约 `BLOCKED`，没有签发令牌。** 本轮生成的是绑定真实状态的只读场景输入，不是 FCL 授权。封存 FIXTURE-02 契约已于 **2026-11-20 00:00:00 UTC**（2026-11-19 16:00 PST）到期，原文件只作来源；没有复用或修改旧令牌，也没有为其顺延期限。

| 绑定项 | 预校核结果 |
|---|---|
| A 模型 | 冻结 MJCF SHA-256 `f2dc05fafac156151564496982ebadad54f828720a2fc76e673458cd1a8fae57` 与 BRIDGE-01 独立读回、SETTLE-03 末态和历史契约一致；重算 12 个场景资产 SHA-256。 |
| 实测末态 | 绑定 `SIM-VT-SETTLE-03_20261119T161332Z_970a5b_physical` 第 128 步、原仿真时钟 `0.25600000000000017 s`；六轴和双指逐名与封存 qpos 一致。Carton 实际世界中心 `(-0.10774454, -0.35981311, 0.00588577111949851) m`，保留实际 4×4 变换，无四舍五入或填回名义 z=0.00625 m。 |
| 固定基座及垫板 | `base_link` 为世界恒等根；底座 STL SHA-256 与历史合同一致。`observed_support` 是独立固定垫板，大小 `(0.1550000011920929, 0.1550000011920929, 0.04) m`、中心 `(0,0,-0.02) m`，冻结 MJCF、独立恢复与历史世界描述完全一致。 |
| 有限工作台 | 独立 `carton_work_support` 固定盒 `(0.32,0.26,0.04) m`，中心 `(-0.07,-0.32,-0.02) m`，台面 z=0，与恢复和历史来源完全一致。实际 carton 投影离台面最近边仍约 52.892 mm，底面的几何重叠为 0.364229 mm，按冻结恢复几何复算；不能用它替代碰撞深度或许可。 |
| 世界所有权 | 已归档世界只含 `diagnostic_target`、`observed_support`、`carton_work_support` 三个唯一实体；没有遗漏另一个已登记环境障碍物。 |
| ACM | 原 SRDF SHA-256 `ac14d9a4de083d30444b3c8e762bc166a61382ec334ac455a93ac792ae6a42c2`，保留其 29 个原禁碰对。未来新许可唯一候选新增对仍为 `base_link ↔ observed_support`，本轮没有应用 ACM；工作台、目标和其他连杆均未豁免。 |
| 阻断 | 仅删 mimic 的只读 URDF 不能变更原碰撞资源，而原 native `Grasp_base.STL` 与冻结 MJCF 在 Link6 上碰撞启用的 `Grasp_base_measured_camera.STL` 不是同一三角表面。两 STL 均 17,564 个三角面，按不计三角顺序、朝向和 STL 元信息的顶点比较，各自有 3,804 个独有面，原始包络也不同。不能把差异视为字符串、文件头或坐标比较容差。 |

**差异来源。** SETTLE-03 冻结的 `measured_camera.py`（SHA-256 `304aebadc77d75e9e35b5232a0651180b93a94f78bbe569b923aac965c61f483`）对已注册摄像头组件的三角顶点施加手眼测量差分，替换 MJCF 中使用的 Grasp_base 资产。同期 `characterization/physical/measured_camera_audit.json`（SHA-256 `c6b12f43ba1d80a3eb4007423470d79c09eefa7a3ac91a22d55c56ea45cda972`）明确记录碰撞凸包变化和原规划器仍加载旧 CAD。该差异在本轮独立复算后仍存在。

以 [候选审计](../audit/current_fixture_candidate.json) 核对全部来源与资产、原 SRDF 对、实际目标坐标和网格差异。[候选场景](../configs/observed_scene.json) 和 [输入请求](../configs/check_observed_state_request.json) 已分别加哈希；均未提交给 FCL。[生成脚本](../source/prepare_current_fixture.py)只有封存读取与静态算术，不加载 MuJoCo 或 MoveIt，也不签发令牌。未来须先核对真实碰撞几何和 FK 对应，再由独立流程把当前模型、世界、原 SRDF、实测状态和检查器二进制一并绑定到短期一次性静态检查；任何这样的新许可均不授权运动。
