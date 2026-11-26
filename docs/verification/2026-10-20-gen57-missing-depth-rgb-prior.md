# GEN57 到位掩码缺口：缺深度像素的 RGB 初始化

## 问题与原因

2026-10-20（America/Los_Angeles）继续排查到位后的
`arrival_fragment_group_original_rgb_identity_required / ORIGINAL_SHAPE_MISMATCH`。
本轮只做离线诊断、源码修复和验证；未重启机械臂或上位机，未查询温度，未发运动或失能命令。
开始时未发现上一轮遗留的回放、回归或自动尝试进程；ROS/GUI 正常进程保留。

原两帧 `1792548361880352258`、`1792548362414543151` 的掩码及外观距离已逐字节/数值复现。
空间裁剪保留完整 native 成员后仍拒绝，不能把裁剪当成充分原因。
高度 P90 硬种子确实偏向右侧，但现有窄带补种、甚至所有可靠近水平内点补种，仍不能恢复上方缺深度的绿色区域。
仅换 Lab 颜色空间也不足以解决。

充分的单变量对照是：**零深度区域超出测量种子的 7 像素膨胀范围后，被初始化为 `GC_PR_BGD`，
并参与背景颜色模型训练。深度缺测因此被当成背景颜色证据，导致同一可见轮廓的一部分被抛弃。**
只改变这些像素的 probable 标签，原 RGB、深度、native 成员、空间裁剪、硬核和所有几何/外观阈值都不变，
两帧恢复完整可见轮廓并通过原形状检查。

| 对照 | 第一帧形状距离 | 第二帧形状距离 | 结果 |
| --- | ---: | ---: | --- |
| 原生产算法 | 0.658994 | 1.529598 | 两帧形状拒绝 |
| 完整 native 成员 | 0.681788 | 0.688309 | 两帧形状拒绝 |
| 既有可靠窄带用于大上表面 | 0.721386 | 1.366383 | 两帧形状拒绝 |
| 全可靠近水平测量内点 | 0.860590 | 0.935415 | 两帧形状拒绝 |
| Lab 颜色空间 | 0.855952 | 0.659514 | 两帧形状拒绝 |
| 缺深度 probable 前景初始化 | 0.180281 | 0.180572 | 两帧通过原 0.4 阈值 |

最后一项相对原算法分别新增 5,201/7,688 个 RGB 轮廓像素，其中 3,638/5,242 个仍为零深度；
没有移除原掩码像素。两帧的空间裁剪种子与硬前景核心均逐字节不变。
新增 RGB 所有权不等于新增深度，后续几何仍只取当前有效测量点。
早期诊断探针对全部无效深度改变 probable prior；最终生产规则收窄至零/NaN 后，
四帧回放中原两帧的掩码 SHA、形状与颜色结果与该探针完全一致，因果结论以收窄后的生产复验为准。

## 修复范围

唯一生产修改为 `src/alicia_grasp_modes/src/alicia_grasp_modes/rgb_instance.py`，
SHA256 `3d400dd2e17f3b1ac6a2078e85c9a4b9a855d4c7402b0bc4aca291312b467b0a`。

在具备 geometry 且当前搜索区域 RGB 已全部通过有效性检查时，
仅把 `NaN` 或 `0` 深度、原标签为 `GC_PR_BGD` 的像素改成 `GC_PR_FGD`。
负深度、正负无穷和正值超量程不借此提升。
随后原确定前景、实测支撑背景和三像素边框覆盖这些软标签；
原核心保留率、连通性、面积比、候选几何、身份、三帧、来源与时效门保持。
没有填补深度、降低阈值、选择固定候选或绑定本次物体尺寸/颜色。

新增指标记录 probable 策略和最终参与初始化的像素数，不能将其解释为实测前景或执行授权。
初始参考掩码在新算法下可能变化，因此旧冻结参考和新算法重建参考必须分开验证；旧证据不覆盖。

## 已完成的四帧验证

同一 `ObservationArrivalConfirmation` 顺序处理三个原在线评估且完整录到的精确源：
`1792548361880352258 → 1792548362147817611 → 1792548362414543151`。
旧算法四帧均拒绝，确认集合始终为空；修复依次得到 1/3、2/3、3/3。
第四源 `1792548362680734872` 通过固定第三帧模板下的 fragment recovery、原几何/外观检查及 staged tracker/refine。
旧 recorded 参考与新算法重建参考两种模式均通过；原 anchor、记录输入与历史掩码保持。

这些是冻结输入的计算验证，不制造原运行中的 qualified ACK，不证明原线程调度或三秒截止能按历史时序完成。
原脚本逐帧重新建 confirmation 的两帧测试只证明单帧结果，本次已增加连续实例验证。
原参考 measured-face 按生产方法尝试构建，返回
`measured_face_support_normal_inconsistent`；本次通过原 histogram/shape 分支，不伪造 fallback 证据。

带 syscall 跟踪的旧参考候选回放总墙钟 25.889 秒（包含源码冻结、文件读写和跟踪），
不能当成在线性能；三个到位帧分别 0.486、0.340、0.351 秒，下一帧 0.394 秒。
新参考模式整次墙钟 5.025 秒、累计 CPU 3.104 秒，三个到位帧 0.299、0.291、0.281 秒。
均为离线实测，未宣称历史在线提速或满足整条运行期限。

## 回归与消息交接

首轮定向 176 例为 169 通过、7 失败：两项旧断言要求缺深度初始化为背景，与本次目标契约冲突；
五项新测试误把“初始化未提升”写成“最终 RGB 必须判背景”，该断言本身超出了策略约束。
原失败日志保留，不能记成通过。

旧 `test_observation_arrival_probable_foreground.py` 先完整备份，
只更新 `missing` 和 `nonfinite_depth` 两项标签期望；其十个参数用例保留，
函数改名为 `test_current_depth_proposals_and_missing_prior_never_add_hard_foreground`。
其余八项期望、硬核心/支撑/边框、重试/邻物/面积保护未改。
独立 AST 复核确认除了函数名、这一条断言和注释外完全相同。
旧用例身份映射已在完整回归中显式核对，不声称旧断言未变。

| 验证 | 结果 | 实测墙钟 |
| --- | --- | ---: |
| 修复契约后的重点回归，14 文件 | 280/280，零失败/错误/跳过 | 76.001 秒 |
| 完整声明范围，348 文件 | 9,893/9,893，零失败/错误/跳过 | 374.495 秒 |

9,893 = 原 9,766 项的当前契约 + 106 项额外已有用例 + 21 项新用例。
五份额外已有文件覆盖 RGB 分割、阴影、到位重试与有效域等，原历史 9,766 集合并未包含它们，不能漏跑。
除明确的旧测试契约更新外，其他历史测试与 fixture 字节均未改。
冻结 1,089 份来源，六 worker 各自独立临时目录、日志、守卫和模块来源审计，数值库各一线程。
独立核验 2,005 个来源条目、精确用例并集、十项函数改名映射、当前源码与实测快照完全一致；
无漏项、重复、外部边界访问或外来导入，离线进程组全部关闭。

完整回归累计 pytest CPU 2,169.431 秒，除以墙钟约为 5.79 个逻辑核的平均使用量；
采样进程组 RSS 峰值 2,615.7 MiB，整机可用内存最低 6,055 MiB。
这是本次测试负载的实测，不是线上机械臂各阶段性能，也不把并发配置数当成实际利用率。

新用例覆盖尺寸、旋转、颜色、零值/NaN 孔洞、独立同色邻物、实测支撑背景、缺全种子、未观测 RGB、
负值/无穷/正值超量程 prior 保持，以及原阴影/短侧面/连通/面积和交接拒绝规则。
额外八组旧模块/修复模块对照中，缺深度面的召回从 27.9%–38.7% 恢复到 100%，
真背景误增均为零，原深度逐值不变；这是有限合成泛化验证，不是任意场景成功承诺。

真实三方离线回调链已通过 `owner_handoff_r6`：producer 的第三帧才发布实际 object/mask/status 与 qualified ACK；
remote 完成同源 join 后产生自己的 qualified ACK；Task 的真实 `_observation_measurement_finish`
核验双 ACK 和实际 object 后发布 qualified；producer 的 qualified 回调产生固定站位 marker，
第四原录制源经真实 process 得到 tracked/ready，marker 不滚动。
原 executing/requalifying 请求逐字段保持，原三秒 capture 期限未延长；
SDK 源时间和原 bag receipt 均不得晚于虚拟当前时间。
这条链尚未执行后续远端预测/注册、接触规划或实机动作；虚拟消息时钟不证明历史线程调度或实机期限。

`owner_handoff_r6` 的模型/手眼上下文使用了显式标注的测试值，度量几何始终来自原精确 TF。
随后已离线还原全部 909 项历史启动参数，全量 canonical SHA256
`d0c1444d3032b968f3f06952f4a2f3e381dc4b373e406189a7300b52a0c29787` 与原启动记录完全一致，
22 份已绑定启动来源前后字节一致，没有查询实时 ROS、启动节点或上传参数。
仅替换模型/手眼参数的 `owner_handoff_r7` 因原 source_id 不匹配而明确停止；
source context 还包含原 observation-view 参数，不能忽略这一差异或改 digest 放行。
最终 `owner_handoff_r8` 使用已核验的全部原参数，加上原录制的运行时 camera/perception/selection，
严格重现原参考 source_id
`75d0790ead031ffc08829672399d377e83d507ff4822d51baef47c3793603097`，
再次通过真实三方资格回执和第四帧 tracked/ready 交接。
参数占位限制由此消除；虚拟时钟、初始测量检查点及尚未进入后续远端预测的范围限制继续保留。
`r8/result.json` SHA256 `650c95a8a025fcf927bc05911c661b48329166fcd312d0cd906cf47d734f2f3a`。

r8 独立系统调用审计仅发现起始 Python exec，没有网络访问或子进程；847 次写打开均在本轮输出目录。
输入、166 个实际导入模块、冻结源码和执行前复制的 runner/helper SHA256 均读回一致。
真实 Task 还发布了 `contact_replan` near-field phase，但只进入内存消息收集器，没有继续远端注册/预测或接触计算。
带 strace 整次墙钟 15.330 秒、CPU 8.129 秒、峰值 RSS 266,700 KiB，仅是离线回放资源实测。
审计 `owner_handoff_r8/syscall_audit.json` SHA256
`e8b03290a9f625e1c7f0129e46bc08f495818686d6979a0d1b3ec3bf42bde372`。
六个回归 worker、协调进程及两种回放脚本均已退出；未停止或重启 ROS/GUI。

## 证据与剩余范围

所有实验输出在 SanStand，未上传、未清理；源码与入口脚本保留项目。
以下目录相对外盘 `ros_log/full_latest_gen41_restart_20261018T011222Z/`：

- `gen57_resume_r3/actual_attempt_r1_geometry/missing_depth_prior_fix_r1/`：旧源码与旧测试备份、独立源码/测试审查及因果证据表。
- 同级 `mask_identity_replay_r2/`、`seed_geometry_diagnosis_r1/` 及各 `*_counterfactual_r1/`：原样复现与单变量对照。
- 同级 `arrival_chain_baseline_r3/`、`arrival_chain_candidate_r1/`、`arrival_chain_candidate_reconstructed_r1/`：四帧、冻结来源、输入 SHA、系统调用审计。
- `verification/missing_depth_prior_targeted_r1/`：首轮定向原失败结果。
- `verification/missing_depth_prior_focus_r2/`、`verification/missing_depth_prior_full_r2/`：重点与完整回归、各 worker、实测资源与独立精确核验。
- `verification/missing_depth_prior_freeze_r2/manifest_closed.json`：完整冻结清单，SHA256 `f2e3cf4d1798a62875173a4657eba57c78eb50a65ff065b4c8e107aef98feb55`。
- 完整 `result.json` SHA256 `8a332657019ad0790a53e9a71bd5459cafd51d956b759dcfe00a89fdd7a477a9`；独立核验 SHA256 `1800bacf740ba45208966296de430ba663764e8ccf439c5bd11b04b8c996451e`。
- `gen57_resume_r3/actual_attempt_r1_geometry/owner_handoff_r6/`、`owner_handoff_r8/` 及同级 `historical_parameter_reconstruction_r1/attempt_2/`：三方真实回调链和历史参数重建；中间失败原件均保留。
- `gen57_resume_r3/actual_attempt_r1_geometry/missing_depth_prior_fix_r1/final_documentation_r1/`：写前文档无损备份、最终证据清单、镜像与进程检查回执。

本轮没有重启节点加载新源码或完成运行验收，未取得新的实物抓取结果。
运行验收仍需绑定新节点实例、当前配置的远端预测依赖、实时反馈与原执行检查；
历史抓取失败及此前补偿/接触交接未完成项不因离线通过而改写。
