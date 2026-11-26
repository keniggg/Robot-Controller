# 新模型构建后的八项验收入口

本次完成八项 Python 验证器与可供未来隔离进程调用的静态平衡点、状态和碰撞采集代码。真实新 MJB 尚未生成。当前结果为软件接口通过替身验证，真实新模型验收一律待运行。脚本使用独立审阅者交付的清单 SHA-256 检查输入字节。清单摘要必须经独立渠道确认。参数本身不能鉴定输入者身份，也不能签发构建预算。

| 入口（validators/） | 自动执行的验收 | 真实输入的来源和仍需补齐的证据 |
|---|---|---|
| model_structure_check.py | 比对模型维数、2 ms 时钟、重力、积分器、牛顿求解器、八轴地址/轴向/限位/力限、八路位置伺服传动/增益/阻尼、指间等式、相机位姿和显式排除。逐个核对装配层级、相对位置和姿态。十个碰撞网格分别从编译顶点恢复到刚体坐标，匹配源 STL 的顶点与三角面多重集。 | 06K 的 model_fields.c 产生原生读数。native_evidence.py 补充刚体、固定相机、显式排除及网格数组。必须从独立复核的新 MJB 及相同的加载实例采集。STL 原字节须与 basis/meshes.csv 对应。网格误差阈值取模型坐标尺度乘八倍 float32 epsilon，仅用于编译几何字节的读回诊断。 |
| state_108_check.py | 从新平衡点八轴实际坐标和冻结行 0 重建 8191 按位布局。检查模型位置限位、八路残余加速度各小于 06C 的 1e−8 口径、零速度与热启动、外力清零、等式激活、时间 0。按小端 binary64 对比前后 864 字节。 | static_producer.py 对已核验模型的独立 scratch data 使用 mj_forward 求固定八路参考下的静态平衡，检查接触数 0、一个有效等式及残差，再向隔离主状态一次 mj_setState / mj_getState。未在真实新模型运行。实际双指位置限位分别为 [−0.05,0]、[0,0.05] m，参考各为 −0.02499/+0.02499 m。 |
| fcl_85_check.py | 实际模式先核几何、状态和原生库字节，再核同一 process/model/data 身份、前后 108 槽、每一对 i/j、碰撞位和有限正净距；输出最小净距。 | native_capture.cpp 调用 06K 原生 C++ 同状态 BVH/box 查询，执行 85 次 fcl::collide，分离对再调用 fcl::distance。已有调用方接口、结构导出、C 与 C++ 语法检查。本轮没有链接或动态加载此库。未来宿主须独立核验实际进程映射并传入现有句柄、私有 MjData、来源摘要及唯一进程身份。 |
| geometry_136_check.py | 从 compiled active geometry 的 17 个标签与刚体重建 136 组无序对。原规则中须查询 85 对、SRDF 排除 29 对、固定安装 1 对、固定环境 21 对。 | 同一新模型的结构读回、十份 STL 和真实编译后顶点/三角形。静态配对分类不产生连续空间的距离证书。 |
| terminal_set_check.py | 从新包读取 24 维形状与正尺度，逐枢轴精确有理数正定性检验。对第 5 条带的 63 节点、32 叶重验划分；重算 Schur 与直接范数预算。新模型分域还执行基于 06F verify_cover.py 的原始记录重放，核对模型和区间 oracle 字节、父子、输入/输出摘要、两种预算及浮点转移绑定。 | 需新模型区间系数界、经过独立审阅的定向数值 oracle、FP 转移和 32 叶原始证据。规范化树的两个坐标对应已映射的公共/次级生成元。生成元到 24 维的映射、逐叶区间包络与底层 CRB/求解器舍入界由新模型的证明生产者提供。旧报告不足以生成这些输入。 |
| prefix_247_check.py | 重建 247 个冻结前缀，逐前缀汇总所有可能引用行和在途子情况。 | 需独立核验的新模型 247 行可达状态/区间图、形状隶属度上下界、保守局部几何域和原参考表。 |
| timing_493_check.py | 枚举当前行/尚存一条后继行两种时序（末行只有一种），重算 493 分支。 | 同上；只有实际通过有限图重算且原生算子与图已独立绑定时才能解释为新模型证据。 |
| inflight_986_check.py | 每个时序枚举 0/1 在途步，复用向外取整的八轴速度/漂移与耦合判据，重算 100 步停稳窗、至少 100 步附加保持窗及最迟合资格边界，同时核对有 85 项正净距的封闭局部域。逐项结果保存在 computed_rows.json。 | 程序接收已审阅的可达图、成员性区间及局部距离界。区间跨越终端边界时不给予“已进入”标签。测得的物理停止时间及真实墙钟延迟仍无本轮证据。 |

## 调用与封存

在固定的、持久化的审阅台账中，每个阶段和清单摘要预留一次尝试。调用形式为 `/usr/bin/python3 -s -B validators/state_108_check.py --manifest /path/to/manifest.json --manifest-sha256 <独立审阅摘要> --ledger /path/to/fixed-ledger`。固定协议版本为 `06K-PREBUILD/post-build/v1`，MuJoCo 版本 3.2.3。清单包含 build_id、模型及源配方摘要、模式和每份输入的相对路径/摘要。真实输入只允许 new_model 域。软件输入必须显式加 `--fixture` 且使用 synthetic 域。读取时拒绝跨目录、链接、身份不符、缺项和字节不符。脚本保存提交清单、收到的阶段原始回执、结果、输入身份和 SHA256SUMS。拒绝或中断均保留预约；同一台账内给定清单的同一阶段不能重试。这是离线验收台账，不负责机外防回滚与正预算授权。

`software_final/inputs` 及同级清单是能实际运行的替身示例。真实数学包还须提供 terminal_kernel.dependencies 的 oracle_binary、coefficient_bounds、native_fp_transfer、direct_metric、strip5_domain 等，以及 native_summary、native_tree、native_oracle、native_cells。新模型几何包附 native_capture_library、mesh_arrays（v_网格名/f_网格名）、stl_网格名。所有真正的后端输出须先由宿主写入、封存，再由独立审阅者确认整包摘要。加载宿主、候选动态库签名与进程映射、底层新模型证明的生成和完整资格审查是外部前提。测试者从提交包自行抄出的摘要只适用于软件测试。

`native_syntax_receipt.json` 保存两个只做 `-fsyntax-only` 的实际编译器记录。`fault_tests.json` 保留八个入口正控、四个指定故障及附加负控。`component_tests.json` 保存网格/装配专项替身结果。原模型零加载，原生 FCL 实际查询、模型积分和主状态恢复各为零。脚本不启动构建，正式资格仍待独立审批和运行证据。

默认用户环境会混用 NumPy 1.24.4 和系统 SciPy 1.3.3，加载 spatial/optimize 时出现 typeDict 缺失。以 /usr/bin/python3 -s -B 使用配套的 NumPy 1.17.4、SciPy 1.3.3 后，两个依赖导入及五项网格/安装来源替身均通过。见 validators/provider_environment.json。将来导入 MuJoCo 需要独立核验实际宿主依赖与映射。
