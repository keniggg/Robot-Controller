# SIM-VT-FIXTURE-02 固定安装仿真场景契约

**FIXED_FIXTURE_CONTRACT · PASS（纯仿真，新条件）。** SUPPORT-01 的原 (z=0) 无限平面属于合成目标工作支撑，无法确定与基座有安装关系。本轮继续保留原 `start_valid=false` 和五条深度约 0.149 nm 的原始接触记录。新场景单独定义固定基座安装垫板和目标工作台，两个上表面均为原 `z=0`。此处的安装关系是显式仿真建模假设，真实安装测量与安全结论仍缺依据。 [冻结契约](../configs/fixed_fixture_contract.json) · [原始 SUPPORT-01 回执](../audit/support01_baseline/)

| 实体 | 定义与依据 | 保护 |
|---|---|---|
| `observed_support` | 独立垫板，中心 (0,0,−20) mm，底座 STL 的 XY 包络 155.0000012×155.0000012 mm，厚 40 mm 为新登记的仿真假设 | MoveIt 只允许它与固定 `base_link` 配对，其他刚体继续检查 |
| `carton_work_support` | 独立盒状工作台，中心 (−70,−320,−20) mm，320×260×40 mm。XY 来自原箱体中心采样矩形 + 50 mm 水平外扩 | MuJoCo 保留工作支撑碰撞和原摩擦，FCL 对所有机器人链接检查 |
| carton 与原 A 机器人 | 沿用已验证的父模型、目标原几何与惯量、关节、夹爪、相机、积分和执行器参数。新场景不改变目标位姿或 50 mm 指令 | MuJoCo 3.2.3 实编译同维度，模型及资产哈希与场景清单绑定 |

工作台与基座的最小水平间隔为 112.5 mm。独立几何计算显示，初态 carton 投影距工作台最近边缘 52.892 mm。MuJoCo 中垫板作为固定 world 子体加入，工作台保留 `detected_support` 的独立对象和固定位置检查。原 STL 及其最低层未修改。 [模型绑定](../models/fixture_scene/binding.json) · [静态几何](../figures/FIXTURE-02_scene.png)

独立源码改动位于 `moveit_native_core_fixture.cpp`、类型化入口 `research_fixed_fixture.py`、研究版 `a_physics_run.py` / `a_physics_worker.py`，以及研究版 `research_carton_scene.py` 的源组标识。原源树、原 URDF/SRDF 和原执行程序继续从封存来源读取。辅助脚本负责场景构造、原配方编译、原生测试和封存。 [C++ 差分](../source/moveit_native_core_fixture.patch) · [研究 worker 差分](../audit/patches/a_physics_worker.patch)
