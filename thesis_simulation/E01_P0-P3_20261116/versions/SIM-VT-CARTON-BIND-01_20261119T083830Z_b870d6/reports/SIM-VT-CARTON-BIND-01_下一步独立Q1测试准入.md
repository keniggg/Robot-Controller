# SIM-VT-CARTON-BIND-01 独立 Q1 测试准入

| 验收项 | 本轮结论 | 决定依据 |
|---|---|---|
| CARTON_MODEL_BINDING | **PASS** | 原隔离 worker 生成并编译，XML 字节一致 |
| CARTON_INITIAL_STATE | **PASS** | 同模型 reset、接触、限位与相机预检通过。规划侧单列 |
| NATIVE_PLANNING_AND_GUARDS | **BLOCKED** | 原 FCL 静止初态拒绝，定位到基座与支撑平面 |
| NATIVE_DYNAMIC_PILOT | **BLOCKED** | 0 次新动态试次，0 个实际步进 |
| RGBD_TACTILE_CAPTURE | **PARTIAL** | 1 张步 0 合法仿真 RGB-D，无动态触觉 |
| ONLINE_DELIVERY_READINESS | **BLOCKED** | 无动态曝光、抽象触觉或实际决策消费。静态 YOLO 无锚点 |

本轮接入证据适用固定 carton 场景组件调试。未来应先补齐原 FCL 和物理场景的支撑几何一致性及同模型放行证据，再运行一次独立的开发先导。若先导有新数据，需核验按同一 run/frame/step 关联的视觉与触觉交付和决策实际引用。Q1 阈值与代码沿用封存版本。无新增 T1–T6、无自主未知物体抓取、无正式训练或控制对照。正式 M0–M6 继续 **HOLD**。 [验收机读记录](../results/acceptance.json) · [来源与停止记录](../audit/decision_log.jsonl)
