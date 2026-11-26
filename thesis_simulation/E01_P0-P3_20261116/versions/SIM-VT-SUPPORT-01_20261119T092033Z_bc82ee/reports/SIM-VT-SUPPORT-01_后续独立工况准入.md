# SIM-VT-SUPPORT-01 后续独立工况准入

| 验收项 | 状态 | 实际依据 |
|---|---|---|
| SUPPORT_GEOMETRY_ALIGNMENT | **PASS** | 同一基座 STL、原变换、(z=0) 支撑、初态关节、目标位姿和 50 mm 开口均核对。 |
| SUPPORT_COLLISION_SEMANTICS | **BLOCKED** | 已解释同 weld 过滤与 FCL 世界对象判定差异，未有安装授权或无穿透误差预算支持修正。 |
| NATIVE_FCL_START_VALIDITY | **BLOCKED** | 原 `start_valid=false` 原样复现。 |
| NATIVE_PLANNING_GUARDS | **BLOCKED** | 未签发原生轨迹或执行许可。 |
| CARTON_DYNAMIC_PILOT | **BLOCKED** | 新动态试次 0，新增积分 0。 |
| RGBD_TACTILE_CAPTURE | **BLOCKED** | 本轮无采样。上一轮初始化 RGB-D 局部证据仍可回查。 |
| ONLINE_DELIVERY_READINESS | **BLOCKED** | 无新成对物理观测或实际消费时钟。 |

当前仍缺可证实的原场景安装支撑几何或源 CAD 的精确基准与导出误差预算。若后续有独立证据，须先由原 FCL 复查同一初态，再完成规定负例和守卫回归，并对拟执行阶段取得真实放行。没有新合法物理源组可计入 T1–T6。正式 M0–M6 保持 **HOLD**，本版停在 P2。 [机器可读验收](../results/acceptance.json) · [来源配置](../configs/source_binding.json)
