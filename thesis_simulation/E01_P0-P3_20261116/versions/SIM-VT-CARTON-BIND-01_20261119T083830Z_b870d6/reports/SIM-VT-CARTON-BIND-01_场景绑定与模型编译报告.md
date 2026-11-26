# SIM-VT-CARTON-BIND-01 场景绑定与模型编译

**A · CARTON_MODEL_BINDING · PASS。** 原 source1562 隔离器中的 worker 实际重建并编译了新研究场景。生成的 XML 与 E02-B 封存 carton XML 逐字节一致，重算 SHA-256 为 `e2821dfa90f275170b9acef6eb8cd2cf41e436f9d12b4a1df5171b83af205dc0`。模型文件内容相同。新场景、初态和运行记录各有独立身份，历史 r1583 的 30 项物理验收不迁移到它。 [模型编译回执](../models/worker_preflight_03/research_carton_model.json) · [隔离回执](../models/worker_preflight_03/isolation_result.json)

## 接入范围

- `a_physics_run` 和 `a_physics_worker` 的独立研究副本接收 `--research-carton-scene`。其来源清单与临时图元、旧检查点、闭合/轨迹组件及生产任务图互斥。本轮运行分支只支持一次有界的原重力/位置伺服静止观察。原 `world_object.py`、原生规划器、控制器和原仓库均沿用封存来源。
- 原构造器先校验固定静态 A manifest、ZIP 和机器人网格，再执行已知相机派生。为核对 r1583 母模型，使用原纯函数重构 r1583 的历史合规图元，并用原编译比较函数验证只差 r1583 已验收的夹指联动求解参数。随后从已核验的母模型加入 carton 目标体、纹理、材质和皮肤，正式重编译，并在创建动态 worker 的 `MjData` 前完成绑定。
- 第一次零步进预检原样保留了原联动对照参数作用域拒绝。第二次严格比较发现，r1583 原图元参数与默认 A 参考盒不同。第三次使用 r1583 原图元来源完成母模型复核。三次均未释放物理积分。 [原始日志 01](../models/worker_preflight_01/stdout.log) · [原始日志 02](../models/worker_preflight_02/stdout.log) · [源清单](../audit/execution_source_manifest_v04.json)

## 实测编译身份

| 项目 | 结果 |
|---|---|
| r1583 母模型 | `2f7b9f6f…`，11 个 STL 与母模型逐字节一致，保留 Link6 测量安装镜头及其碰撞网格 |
| 生成模型 | MuJoCo 3.2.3，2 ms，nq/nv/nu 为 15/14/8，六个转动关节、两滑动夹指、八个位置伺服、一个目标自由关节 |
| 机器人参数 | 87 项数值与选项逐项相等，含相机、关节、惯性、联动、碰撞排除、求解器和执行器范围。独立初态脚本另复核 186 个编译数组及物理选项 |
| 目标接触 | `target_obb` 是目标唯一参与碰撞的几何。 `carton_side_proxy` 的两种接触掩码均为 0，纹理皮肤只参与显示 |
| 代理假设 | 78.4×25.71×12.5 mm，5.249125 g，惯量 [3.57489077e−7, 2.75701980e−6, 2.97781291e−6] kg·m²，摩擦 [0.1, 0.005, 0.0001]，沿用 E02-B 冻结定义 |

绑定已通过。运行适用范围由同模型初态、原生 FCL 和对应阶段守卫分别判定。 [生成模型](../models/worker_preflight_03/scene/model.xml) · [冻结输入](../configs/research_scene.json)
