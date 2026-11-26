# SIM-VT-FIXTURE-02 FCL 精确配对与负对照

**FCL_COLLISION_REGRESSION · PASS。** 真实 MoveIt/FCL 共 **26/26** 项，含 1 项正例、1 项 ACM 差分和 24 项拒绝验证。在同一新场景及同一初态下，无契约时保留拒绝，精确契约时 `start_valid=true`。从两个原生场景读出完整 ACM，唯一新增允许对为 **`base_link ↔ observed_support`**，原允许对和默认项均保留。 [实际原生测试](../tests/native_fcl_regression_v02/results.json) · [ACM 差分](../tests/native_fcl_regression_v02/acm_difference.json)

专用 C++ 分支要求模型、场景、契约摘要和有效期匹配，基座及碰撞体变换恒为单位；垫板、工作台及目标三对象的 ID、精确尺寸和姿态匹配。原生 `scene.checkCollision`、限位及密集路径检查均继续运行。诊断障碍仅可进入原生 `check`，均未获豁免。加到 ACM 的基座—垫板配对在此契约有效时由几何不变量把关，FCL 不再报告这对内部的穿透。 [修改范围](../source/moveit_native_core_fixture.patch)

| 负对照 | 实测结果 |
|---|---|
| 连杆与工作台 | 同一工作台报告 Link4 接触并拒绝。另加独立支撑挑战体时，实测 Link1、Link2 均接触且仍拒绝；单独 Link2 接触也拒绝。此挑战体并非移动本场景原工作台 |
| 夹指与工作台 | 实测 Link8 与工作台接触，拒绝 |
| 独立障碍物 | 独立障碍物碰 Link6、Link5 和掌部时拒绝；独立障碍物仅碰基座时也拒绝 |
| 自碰撞与目标碰撞 | 实测 Link2–Link8 自碰及 Link8–carton 分开拒绝 |
| 原限位 | Joint1 越界在 FCL 结果中显示 bounds=false；52 mm 指令由原 `50mm aperture exceeded` 拒绝 |
| 物体身份和位姿 | 垫板、工作台位置变化均拒绝；垫板尺寸替换、垫板缺失、同 ID 重复均拒绝；以原无限 Plane 冒充垫板拒绝 |
| 契约绑定 | 模型、场景、契约摘要不匹配均拒绝。缺契约保留实际碰撞拒绝；过期拒绝 |
| 基座与通用接口 | 独立负例把基座碰撞原点偏移 1 mm，收到 `FIXTURE_BASE_TRANSFORM_CHANGED`。任意 ACM override 及诊断请求规划均拒绝 |

第一次测试的重复 ID 用例实际安全拒绝，但测试先预期重复字段错误。MoveIt 在更早的形状数量检查就拒绝了。保留第一次失败回执，修正测试断言后原二进制通过完整回归；源码中的拒绝逻辑未因此改变。 [第一次回执](../tests/native_fcl_regression/results.json) · [全部测试明细](../tests/regression_summary.csv)
