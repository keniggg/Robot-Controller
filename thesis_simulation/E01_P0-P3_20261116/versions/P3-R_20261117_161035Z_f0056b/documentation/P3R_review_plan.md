# P3-R 验收与旧交付保护方案

此文件是新版本方案，不是运行结果。实际新根为 `/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/P3-R_20261117_161035Z_f0056b`。旧工程保留P3=PARTIAL；旧63帧、43项测试、11图22文件的回执只作既有基础，不重跑，也不能计入新P3-R通过数。

## 隔离与旧资料

新root保留自己的storage_binding、project、datasets、screenshots、videos、figures、reports、logs、source_snapshot和独立本地Git。新命令从新root运行，防止MuJoCo默认警告日志落原cwd。旧README、报告、stage_gates、experiment_manifest、figure_manifest、data_lineage和正式图片不得覆盖。

主执行者已在新root/source_snapshot/parent_protected_baseline.json冻结37项旧锚点，作为canonical保护表。本审查另在old_delivery_baseline.json实际哈希34项关键索引/图表并保留675项旧experiment_manifest声明SHA；本审查未重复读回全部675项，也未重复旧测试或仿真。新工具前后核验canonical旧锚点。

## 本轮动力学表述

从历史约230s预抓取状态初始化一次，之后以记录dense ctrl每2ms真正mj_step约18.65s并做有限保持，覆盖三个人工几何。这是“记录命令驱动的新动力学组件试验”，不是逐帧恢复qpos重渲染，也不是原未知物体完整规划/补视/控制闭环。初始化状态、控制输入来源分别记录路径、源行与SHA；推进期间不能覆盖qpos制造轨迹。人工几何不称carton实物数字孪生。实际时长、保持标准、阈值与停止条件由主执行者冻结；失败有限保留，不自动调参重试到通过。

用户阶段为S0初始观察、S1机械臂接近、S2首次接触、S3持续闭合、S4双侧接触后保持。无lift授权。S2以本轮实际目标-夹指接触判定；S3区分闭合命令与实际开口；S4核实独立左右接触和预声明保持时间。MuJoCo力只代表仿真模型，不是未经标定的真实电子皮肤测力。未达到阶段就保留未达到/失败及原因。

## 退化证据层

A保存理想RGB-D。B0只在同相机域、同栅格、同配置且同历史场景条件重放实测局部模板；它验证历史依据与接口，不能标定新的人工动态场景。

B1可进行“局部实测模板转移压力测试”，保留原模板路径/SHA、支持域、condition_id和原条件→新条件的变换/失配，明确 `transfer_assumption=true`、`calibrated_for_dynamic_scene=false`。B1属于敏感性分析，不能称新物体、距离或新场景失效率已经实测。不放宽旧degradation.py的condition guard；转移分支只在新version显式实现。

C的噪声、异常、边界、丢帧、重复和延迟为明确假设；十帧静态波动不等于通用噪声sigma。原生640×480支持域与矫正653×489额外12117结构空白分别保存，不能把结构空白拟合随机失效。参数记录来源、分布、单位、seed、阶段和通道；退化结果不覆盖理想原始数据。

## 新结果验收

P3R_acceptance_matrix.csv逐项规定新动力学、S0–S4、视觉/FOV、观测隔离、A/B/C、时钟、自动保存、连续视频、图表重建及收尾证据。文件完整不能替代物理阶段通过；对象/阶段不完整时分项PARTIAL/FAIL。真实YOLO按调度调用，未调度帧不冒称fresh mask；无检出可离线记IoU=0，未调度IoU保留null。可见表面质心/PCA是代理观测，不能拿物体原点真值计算所谓完整6D误差。

统一截止为2026-11-17T17:06:54Z（America/Los_Angeles 09:06:54）。新图工具调用deadline_guard检查policy与两处暂停flag；每图和输出文件前检查，期限/暂停时保存已完成产物回执并停止。不得截止后自动推进。完整试验结束同样停在P3-R审查点，不启动正式E01、E02、训练或硬件。
