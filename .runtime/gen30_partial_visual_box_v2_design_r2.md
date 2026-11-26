# 有边界误差的部分盒顶推断：独立审查后方案 r2

状态：2026-10-16 UTC 离线设计。未修改生产、未生成可执行模型、未启动 ROS 或硬件动作。当前 GEN30 其余修复及全回归源保持冻结。本方案必须经独立评审后另立实现批次。

## 已验证的范围

固定旧 3 帧及当前 3 帧各重放一次同一隔离方法，没有阈值搜索。当前第 3 帧有一个名义解释可形成 57.450 × 38.175 × 19.888 mm 盒形；保留原占据、内部洞、实测冲突、高度和精度上限后通过诊断模型条件。第 1 帧内部洞 0.0245 大于原 0.02，第 2 帧及旧 3 帧有未解的顶/侧测深或轮廓归属问题；它们没有因此升级。

当前成功解释的角局部覆盖本来均至少 0.8，所以不能称删除角门是本次成功的必要原因。有实证的改善是使用真实线方向拟合及在位置区间之外核验外侧测深。将角局部覆盖从条件改为审计，是部分轮廓推断的必要设计区别，需要单独的缺角正例和非盒负例验证。

当前第 3 帧保留原 4.73553° 朝向预算，四边分别承担 2.404 / 9.087 / 1.713 / 6.258 mm 预算（lower-y / upper-x / upper-y / lower-x）。解析计算所有顶点和转角区间极值：最佳固定中心下需 49.391 mm 开口，50 mm 只剩 0.609 mm，而原精度预留要求 10.216 mm，因此仍须精度补视。原测量几何中心的窄向偏移为 3.297 mm；若继续用它需 56.674 mm。与原实测 OBB 合并的同一包络为 76.096 × 48.391 × 22.220 mm。

上述 49.391 mm 是 candidate 4 单族的条件投影结果，不能称为完整可行假设集合的最终包络。独立审查发现 candidate 12 的名义解虽被外带反证拒绝，其位置区间仍包含 candidate 4；因此 r1 的“唯一未排除解释”及“所有剩余假设”措辞撤回。

修正后的固定 r2 诊断保留第 3 帧全部 24 个有限线族，名义反证均不删除整族；线位置采用旋转法向的射线支持 offset 范围，约束整条线，不把短 Hough 段端点范围直接冒充全边外推范围；原 yaw 仅扩大不减。每个原 mask 实测点及未知理想像素在支持面到盒高间的有界射线均进入外近似。全族外近似开口为 99.239 mm，仍拒绝。此大值是保守外近似，**不是实际物体宽度，也不是证明了最小必要开口**；表明必须通过有依据的联合参数约束收紧集合，不能直接部署“全并所有宽盒子”的拒绝策略。

本结论是“可形成名义盒形假设，但当前完整定位/朝向误差模型尚不足以放行”。不是“已经可以抓”、不是“盒形不存在”、也不是已证明补视执行成功。

## 误差来源与尚未闭合的问题

- 当前隔离脚本的 ±0.5 理想像素，只表示理想输出格定位；不是完整相机误差界。
- `rgbd_rectification.py` 已有源像素单元的连续光线范围证明。其 `source_cell_extra_margin_px` 已包含源单元映射到取整目标中心后的额外覆盖；当前约 `[0.6128,0.6002]`。不能又把 `center_quantization` 重复相加。深度光束应沿既有合同行为使用 `0.5 + extra_margin`，或更精确的逐源单元光线范围。
- RGB 使用 inverse map + bilinear interpolation。深度 forward-cell margin 不能自动当成 RGB 边线定位证明。新 RGB 边线模块应绑定 `rgb_inverse_map_sha256`、源/输出内参、valid mask；利用每个实际边像素参与插值的 4 个源单元及 Canny 导数邻域，计算其源射线支持范围。零填充/不可观测 RGB 不可作为物体外边。
- 原 `max(1 mm, 2*top_plane_rms + depth_scale)` 继续明确叫经验预算；平面 RMS 不是标定置信界，不能覆盖所有深度混合、阴影、反光、手眼外参或执行误差。原有效标定/真实关节反馈/执行修正规则继续独立生效。
- 同一平面法向偏移是所有线端点共用变量。目前 4.73553° 预算按端点独立误差处理偏保守；本批不缩小它。后续若建相关模型，必须共享平面偏移变量并证明投影包络包含它，不能直接删掉误差，也不能用不同端点的有利平面偏移拼出较小区间。
- 独立审查还发现，candidate 4 第 2 条边实际 Hough 观测仅覆盖整边 39.4%–101.1%，外带采样却到 12%。共同 plane shift +1.310 mm、合法端点半像素扰动时，12% 位置偏差可达 1.860 mm，超过原 1.427 mm 区间；第 3 条边也有 0.825 mm > 0.594 mm。它尚未证明四条线能共同满足正交约束，不能夸大为完整盒体反例，但足以否定“端点范围已证明整边范围”的推导。
- 当前外侧检查只有一条离散采样带。改变采样距离可能漏掉其它位置的实测冲突。生产条件必须核验整个可归属目标的实际外点及未观测边缘区间，不能依靠新采样线刚好避开冲突。最终 fused OBB 冲突检查不能替代该原始帧全量检查。

## 最小 API 与文件边界

新增 `vision/regular_box_visual_constraints.py`：

```python
build_visual_box_constraints(
    original, camera_geometry_contract, K, T_base_camera,
    support_plane, measured_top_plane, measured_geometry,
) -> VisualBoxConstraintResult
```

纯函数：只读原 RGB、原 dtype depth、原 mask、原标定；不填深度、不改 mask、不连接 ROS。结果含当前线证据、全部有限盒形参数族、逐项否定依据、未解决约束及源哈希。必须显式区分 `nominal_only` 与 `entire_parameter_family` 反证范围；只有后者的可独立重算证书允许排除族。角点局部 mask 覆盖是审计；完整线段证据和有界参数区间承担定位条件。

新增 `vision/regular_box_interval.py`：

```python
project_box_interval(model, direction_base, origin_base) -> ProjectionInterval
enclose_box_interval(model, reference_axes_base) -> IntervalEnclosure
```

这是开口和碰撞唯一共用的投影实现。返回有向上下界、证据哈希、取极值的假设/顶点/角度；不只给一个名义宽度。对每个假设的平移、四边独立范围、完整 yaw 区间和高度预算，解析枚举端点与三角函数驻点，合并所有假设。相关变量暂未证明时允许使用包容的独立范围，但必须说明保守来源；不得为了通过抓取缩小范围。

修改 `vision/regular_box_inference.py`：

- `qualify_regular_box_snapshot(..., *, camera_geometry_contract=None)` 保持 v1 调用兼容；新 v2 分支必须有相同冻结源的 camera contract，缺失时不生成 v2 授权模型。
- 原完整顶面 v1 路线和读取验证保持原样。新增明确的 v2 visual-interval 分支，不用伪造 v1 的 corner coverage 或 `complete_top` 文案。
- `validate_box_model_evidence` 根据精确 version/kind 选择各自完整字段集，拒绝混合字段、未知版本、遗漏假设、非法区间和错误 hash。
- `transform_inferred_box` 对所有假设和公共参考框架执行同一个已接受刚体变换，保留未修改 source 证据并累乘唯一 registration transform；所有包络随之重算。
- `inferred_box_enclosure_vertices` / `enclose_inferred_box_geometry` 对 v2 调用共用 interval 实现，并继续并入原测量 OBB；测量点数组逐字节不变。

修改 `grasp/gripper_geometry.py`、`grasp/tabletop_geometry_candidates.py`、`grasp/contact_evidence.py`：在已有 v1 路径外加入 v2 分派。候选的开口、精度预留、接触高度和最终姿态复核见下文。最外层 contact evidence schema 3 已明确是 inferred geometry，字段仍能表示 nominal + uncertainty + clearance，可以继续嵌套版本化模型；不借此改变 measured evidence schema 1/2。

修改 `remote_grasp6d_node.py`、`observe_return_visual.py`、`observe_return_remote.py` 的严格有限位置：冻结 camera contract、保存 v2 结果、保持 typed precision 结论、构造有源绑定的定向补视证据。若 `current_instance_boundary.py` 消费的是 v2，须改用共用区间包含检查，不再用一个标量 edge allowance 代表四边。不要顺带改动其它已冻结 GEN30 模块。

## 模型 schema v2

保留 v1 模型的外层 source、support、registration、hash 等通用语义，但 v2 使用独立字段集合，`kind=regular_box_inferred_from_bounded_visual_top`。建议主要字段：

```text
schema_version: 2
assumption: orthogonal_vertical_prism_on_verified_support
reference: {center_base, axes_base, nominal_size_xyz_m}
hypotheses: [
  {id, center_base, axes_base, size_xyz_m,
   edge_normal_intervals_m[4], yaw_interval_rad[2], height_interval_m[2],
   source_line_ids, interval_parameterization, qualification}
]
source: {target_identity, stamp_ns, RGB/depth/mask/K/T/geometry hashes,
         camera_geometry_contract_sha256, original_sample_bindings}
search: {deterministic_policy, enumerated_hypothesis_ids, nominal_rejections,
         whole_family_exclusion_certificates,
         unresolved_hypothesis_ids, enumeration_complete}
uncertainty: {empirical_budget_not_certified_error_bound, contributions,
              covered_effects, unresolved_effects}
source_support, registration_transform, model_sha256
```

`reference` 只决定报告/抓取坐标，不选择最易通过开口的一组。多个独立实例不能合成一只盒子；目标身份仍由原流程先确定。每个参数族都要明确保留、**整族实测否定**、或未解。单个名义模型的反证不能代表整族；当前 candidate 12 就是必须保留/继续约束的实例。Hough 上限/分组剪枝若可能遗漏解释，返回未解，不把 `top3` 当成 completeness proof。少 mask 像素/少边、无深度、精度过大均不属于足以删掉另一种解释的实测否定。全局未知不能有界时给 precision 结论，不生成可执行模型。

四条实际可见线段可在角缺深度时决定四个交点；只要位置范围有界，不要求 4 个角附近都存在实测顶点。若仅有 3 条边且第四边没有长度或其它当前测量约束，相关宽度无界，不能从“盒子”假设凭空给尺寸。内部印刷线、顶面向外继续、侧面下沿、邻物、遮挡必须通过当前深度/完整外点核验区分，不能仅选最大矩形或最有利开口。

## 全量测量与不确定区间核验

1. 原顶平面/支持面、有效深度量、分辨率、占据/内部洞、高度及实测冲突条件继续；本次不修改当前第 1 帧的洞条件。
2. 从实际线证据及冻结相机射线支持范围建立共享参数域：同一顶面偏移、同一矩形朝向、每条完整边的 offset 区间。完整线的 offset 随 yaw 共同计算；短观测段的外推误差必须传播到完整角点/边和实际采样域。允许先用独立外近似包容共享变量，不能声称它是最紧可行族。先形成域再检验原始测量，不能先看到反证再扩大带宽将它吞入。
3. 对每个原始实测点，使用参数域的上下界检查其约束是否对**所有**参数值均冲突。只要尚有参数子域能解释它，就保留该子域；可做确定性、有限预算的区间约束传播/分割，未穷尽或上限触发的子域一律保留为未解。只有证书能证明整个子域不相容时才删除，并记录源点、约束和可复算上下界。当前 candidate 12 与 candidate 4 的重叠必须通过联合传播保留/合并，不能用某一条名义采样带判空。

   区间内的实际测深和未知边缘均进包络/未解集合；不是删去的“噪声”。区间外对所有原始可归属目标点检查：同顶面继续、上方遮挡、目标外延、无法归属的竞争实例，分别生成可回溯见证。不要只检查 21 个像素，也不只检查经过侵蚀/过滤的 fused cloud。
4. 可归属的未知像素使用验证过的支持面到盒高范围及实际射线支持构建保守范围；无上界、越出已声明范围、或无法与独立实例区分时 precision/identity 拒绝。不能裁到名义盒框内、填深度、或以当前旧 mask 模板替代实测。
5. 参数域传播必须保持可行解覆盖：可收紧交集，不可为开口挑选最有利点；所有未被整族证书排除的子域均进入包络。生产不直接照抄 r2 的独立过宽全并；若合同仍不能得到足够紧的范围，应明确哪项当前测量不足并定向补视。

   保留所有可能假设的联合范围。如果一个假设能抓而另一假设无法排除且误差过大，整体仍需补视。反之，误差确实足够小才进入现有完整候选/路径/执行门。

## 同一包络贯穿开口、碰撞、注册与闭爪

对实际 jaw 方向及实际 command center，`project_box_interval` 给 `[lo,hi]`。机械爪对称开合，所需物体开口是 `2*max(abs(lo),abs(hi))`，不能只用 `hi-lo` 丢失中心偏移。加原每侧 fit clearance，仍限制实际 50 mm 上限；原 `max(physical_jaw_clearance, width_uncertainty)` 精度预留不变。

碰撞包络调用同一模型/哈希/区间，在规划参考轴的 3 个方向投影，然后并入原 measured OBB。它可以更保守，不得比任何当前假设的同一开口包络更小。原场景碰撞/桌面/夹指和掌部约束仍完整检查。

宽度能放入不等于可闭爪：所有未排除假设必须保有同一对可对应的盒侧面、共同安全接触条带和高度交集。不得把联合 OBB 的外表面改称真实接触面。原方向角/插入方向/接触高度和支撑净空规则继续；任一假设无共同接触范围则请求精度补视。

`contact_evidence._validate_inferred_projection` 用最终实际姿态重新计算同一模型，并逐项比对开口/不确定性/高度/轴。`_validate_inferred_plan_source` 比对冻结身份、时间、原支持面及所有 interval vertices 被 plan 几何包含。注册只接受原多视约束的 rigid transform，不重算更小误差、不换源模型。预抓取/执行/闭爪继续走现有签名 rich plan 和 contact evidence 重算，不允许盒模型失败后回退到较小实测带宽绕开 precision 结论。

## 定向补视的数据流

存在合格 v2 形状模型但开口/precision reserve 不够：保留模型和碰撞包络，`evaluate_inferred_box_contact` / proposal generator 返回 `BOX_INFERENCE_PRECISION_VIEW_REQUIRED`，并在 `targeted_view` 提供最大投影见证、关键边、yaw/center/edge 贡献、当前原始来源和缩小哪一项才能满足现有预算。当前实例说明应区分边线朝向与左侧污染的外延，不把它记录为“尚无双侧实测”。

视觉部分约束存在但尚无法形成可执行模型：使用单独的 `BoxPrecisionDeficit` 只读类型，含同源几何/身份、有限待观测边域、失败条件、`contact_or_motion_authorized=false`。不伪造一个 `RegularBoxInference`。`_prepare_regular_box_snapshot` 保存该 typed result；`_generate_tabletop_candidates` 回传 precision 诊断，禁止改为一般 not-rectangular 或自动转弱接触测量路径。`inferred_contact_precision_view_gaps` 增加独立的 deficit 接口或单独 helper；不能把未经模型校验的 dict 混进现有模型分支。

`observe_return_remote` 使用同 request/selection/epoch/track/source stamp 绑定补视目标；仍要求无在执行/待执行的抓取、原观察阶段预算和原所有观察轨迹/碰撞门。补视只取得新测量，不携带抓取授权。返回后先核新视角的定位误差是否实际减小，再在当前注册帧重走同一模型/候选/最终门；新结果不能继承旧 model hash 作放行。程序失败分类和状态机路由均要验证，不能仅测试纯函数返回了 precision code。

## 独立评审后的有限实现验收

先实现纯模块和 version 分派，再接 shared opening/collision/closed-plan 验证，最后接 precision 路由。所有生产写入等待本设计独立评审；当前已有 6 帧证据是诊断基线，不是 release acceptance。

必要正例：同源完整盒顶保持 v1 行为；可见线决定有界盒形但角深度缺失；长边误差不被无依据平铺到短边；小而可信的宽度/center/yaw 预算能通过真实原开口及余量门。

必要负例：名义模型失败但其参数族含另一个可行模型（candidate 12/4）；短 Hough 段外推到角点的误差；原始全族区间被采样/截断漏删；内印刷线之外还有真实顶面；反证刚好落在外带采样线之间；旁边第二物体/红桌布深度坡；缺一条无任何尺寸约束的边；未知边缘越界；缺角非盒/凹口；一个候选可抓另一个仍可能更宽；共享平面变量错误拆分；强中心偏移；yaw 极值位于端点之间；错误原帧/标定/模型哈希；注册只变部分假设；计划碰撞 OBB 省略误差；闭爪使用旧模型或更小开口。

固定旧 3 + 当前 3 raw source 再各执行一次经评审的完整新合同，明确每源 shape-qualified / precision-required / identity-conflict；不手调阈值使帧通过。当前第 1/2 未达其它条件必须保持失败。通过新的正负例和原完整回归后，才形成另一个精确发布源集合；实际硬件动作仍由根任务按用户授权及现场/执行流程处理。
