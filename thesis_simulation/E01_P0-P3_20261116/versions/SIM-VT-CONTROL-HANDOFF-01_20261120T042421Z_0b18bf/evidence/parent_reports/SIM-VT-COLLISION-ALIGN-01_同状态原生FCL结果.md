# SIM-VT-COLLISION-ALIGN-01 同状态原生 FCL 结果

**SAME_STATE_NATIVE_FCL_PASS：只适用于实测相机三角网和 SETTLE-03 第 128 步。** MoveIt 1.1.16 / FCL 0.6.1 真正调用一次 PlanningScene::checkCollision，返回 collision=false，接触数 0、无碰撞对、未触及接触记录上限。两项距离为同一原生实例对同一状态、同一世界和同一 ACM 的单独只读距离诊断，没有再执行另一试次。

| 原生诊断 | 最小距离 | 最近对 | 同三角表示的 FK 位移包络 |
|---|---:|---|---:|
| 机器人—环境 | 77.902959 mm | Link8 ↔ carton_work_support | 0.369760 μm |
| 机器人自碰 | 111.305321 mm | Link1 ↔ Link4 | 0.718048 μm |

两项均显著超出测得的位姿和三角表面坐标误差包络，没有出现由该包络导致的边界歧义。包络不覆盖不同碰撞表示的模型差异，也不是对 FCL 自身数值精度的通用保证。

一次性契约逐项绑定同一真实八关节、仿真时钟 0.25600000000000017 s、当前 carton 中心（−0.10774454, −0.35981311, 0.00588577111949851）m 和实际 4×4 位姿、原工作台及固定安装对象、两模型和网格 SHA、原 SRDF、FK、检查二进制及 ABI 依赖。新契约已消耗；没有复用或延长过期 FIXTURE-02，唯一新增 ACM 允许对为 **base_link ↔ observed_support**，原 SRDF 的 29 个允许对全部保留，其他无变化。模型无碰撞 padding 或额外 scale。六轴和两指在原生中逐项读回，查询前后的加载网格和 FK 数组一致。

| 表示、对象域 | 结果 |
|---|---|
| 原生 MoveIt：实测相机作者三角网，机器人—环境和自碰 | PASS（本次实际） |
| 对 MuJoCo 编译凸包另做 FCL 查询 | NOT_RUN；只导出真实编译 hull，保留独立表示 |
| 世界对象之间（carton—工作台） | PlanningScene 的本次机器人碰撞查询未覆盖；承托来自封存 MuJoCo 活动支撑记录，当前也有解析几何重叠，不记作 FCL 通过 |

[一次性契约](../configs/one_shot_static_fcl_contract.json) · [资格来源及依赖](../audit/one_shot_qualification.json) · [原生完整结果](../runs/native_fcl/native_result.json) · [判定与净距](../results/native_static_fcl_verdict.json) · [独立审计](../results/native_fcl_independent_audit.json)。无新积分、目标写入、规划、动作或硬件连接。
