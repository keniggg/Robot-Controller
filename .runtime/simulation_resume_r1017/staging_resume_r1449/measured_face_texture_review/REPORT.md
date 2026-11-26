# 测量面建立与无纹理外观的只读审阅

**现有源码不能支持“ORB为0导致测量面建立失败”的推断。** 建立测量面时不要求ORB或足够纹理；跨视角身份佐证随后仍依赖纹理/对应关系。1464的premotion可选面为何不存在，仍须以新observer记录的实际调用/异常为准。本次仅读源码及已封口1464报告，没有运行算法、测试、服务或物理，也未改源码/门限。

## 原入口的实际行为

`freeze_measured_face`（observation_measured_face.py:208）先核验source类型与RGB/mask绑定，再用同源深度、内参、已测transform、支持平面提取一个平面面片。它将面片冻结为dense reference，然后构造可选的affine/training缓存。

- `arrival_dense_identity.freeze_reference` :100–140 只筛选纹理格，不要求筛中任何格；可以返回 `texture_cells=()`。
- `FrozenAffineSource` :249–254 在ORB没有描述子时保存 `descriptors=None`，没有抛出“无描述子”的拒绝。
- `FrozenTrainingSource` 样本不足会抛 `TrainingProposalUnavailable('insufficient_fixed_train_samples')`，但 freeze :226–231 明确捕获它并设 `training_reference=None`。这不会单独阻止FrozenMeasuredFace返回。
- 原调用方 :3459–3467 只吞掉 `MeasuredFaceUnavailable`，随后继续原全对象外观路径。owner/source/截止检查产生的普通ValueError没有在这个catch中变为“面不可用”；它们必须按原上层失败路径处理。

因此，一个无纹理的、深度/几何和所有权均满足要求的可见平面，可以建立FrozenMeasuredFace。反过来，均匀物体若没有足够可测平面或深度核，仍会在几何提取处拒绝；“均匀”不提供几何资格。

## 哪些Unavailable会影响建立

以下是源码条件，不是对1464原因的认定。raw source构造阶段与freeze阶段需分别记录。

| 原因 | 实际条件及无纹理物体的关系 |
|---|---|
| `measured_face_raw_source_invalid` | FrozenMeasuredFaceSource构造的编码、dtype、尺寸、时间、config、scale等契约无效；不检查纹理。该构造失败发生在freeze之前。 |
| `measured_face_source_unavailable` | freeze没有收到正确source类型；不是几何或纹理结论。调用方source为None时甚至不会调用freeze。 |
| `measured_face_source_rgb_mask_changed` | RGB或whole_mask与source摘要不一致；属于绑定问题。 |
| `measured_face_geometry_source_invalid` | 内参、刚体变换、归一化支持平面无效；不依赖RGB纹理。 |
| `measured_face_source_inputs_invalid` | RGB/whole_mask/valid/depth形状、类型、无效RGB消费或mask非空等输入契约不满足。 |
| `measured_face_planar_core_insufficient` | 可靠深度法线、前景高度/深度范围与侵蚀后平面核的点数不足或非有限；缺测可能导致，ORB数不参与。 |
| `measured_face_plane_degenerate` | 平面点在二维上不具足够独立分布，或特征值无效；与灰度纹理无关。 |
| `measured_face_plane_not_unique` | 平面迭代拟合后保留不足原核85%；可能多面、曲面、噪声或错误mask。 |
| `measured_face_support_normal_inconsistent` | 面法线与支持平面的夹角超过原config；只支持符合该几何条件的面，并非任意可见侧面。 |
| `measured_face_complete_core_required` | 完整平面硬核点数/比例不足；深度孔洞、边界、法线可靠性可影响。 |
| `measured_face_multiple_complete_owners` | GrabCut后有多个RGB连通owner各承载完整测量核。 |
| `measured_face_unique_connected_core_required` | 无单一连通owner覆盖至少85%硬核。 |
| `measured_face_current_owner_conflict` | 选区包含被深度标成其他面或whole mask之外的像素。 |
| `measured_face_final_plane_residual` | 最终所选测量面的平面RMS超过原容差。 |

最后四类中的GrabCut/连通性既依赖RGB像素又依赖深度硬核。均匀表面或前景/背景色相近可能使分割缺少约束，但这是可验证的分割/owner问题，不能仅凭“没有纹理”断定是哪条理由。局部法线、平面拟合、min_object_points、连通owner和后续描述子是不同阶段，不应混为同一种几何不足。

## 后续无纹理限制与命名范围

已经存在FrozenMeasuredFace时，`corroborate_measured_face` :293–318 先独立提取当前面并检验跨视角平面关系，再估计纹理对应：

- `_affine_proposal` 的 `measured_face_descriptors_unavailable`、`measured_face_insufficient_affine_matches`、`measured_face_affine_unavailable` 明确属于图像对应证据不足。它们**不在premotion freeze路径上**。
- train-only配准的样本/有效域不足等也被转成MeasuredFaceUnavailable；之后的dense验证仍要求分布式纹理证明。
- `measured_face_reference_binding_invalid` / `measured_face_configuration_changed` 是绑定；`measured_face_cross_view_plane_inconsistent` 才是跨视角几何不一致。

MeasuredFaceUnavailable类的原文语义是“缺少额外的面证明，原whole-object路径仍可运行”，并没有声明全部是几何失败。它容纳多种来源，调用方在premotion吞掉reason，造成诊断缺失；不能据此说实现已经把纹理不足判成几何不足。后续common-face与whole-object的身份佐证都可能对低纹理缺少支持，这是算法适用范围问题；是否存在可泛化修正，须由准确失败阶段和反例决定，不能把shape接近或平面相近当成身份正证据。

## 1464目前能支持的判断

已有报告记录：reference source为frame395、sim26.334秒，仍在最初450帧的缺测窗；同源原深度319317个有效像素，派生输入置缺156702个，只余162615个。故障sigma=0，仅有声明的16像素块缺测。arrival首拒frame938已退出缺测窗。这使“参考侧深度不足影响premotion面提取”成为信息量很高的假设，但whole-image像素数不代表物体核上有多少缺测，尚非因果证明。

28个源帧在期限内拒绝身份；首拒colour=0.5381565>0.4，shape=0.0745503<0.4，chroma=0.0413332<0.4。原代码因此先拒绝全对象颜色、允许尝试后备；whole-object ORB reference=0/current=3且无proposal，不能形成对应证据。shape通过只说明轮廓检验未拒绝，不能单独确认身份。没有common_measured_face字段说明该次调用未进入有面分支；还需新observer区分“source缺失而跳过freeze”和“实际freeze抛可选异常”。旧报告没有exact appearance masks，不能以近邻mask/重分割结果声称重放了1464。

## 拿到新exact inputs后优先做的三项

1. **先固定实际freeze的因果入口。** 对齐request记录、freeze_call_index、source_ns/source_id及输入数组SHA，读取原返回/异常reason；只对这组实际RGB/mask/valid/depth/内参/transform/plane/config做一次原纯计算入口重放。保存第一次拒绝及对应有效深度核、法线可靠核、拟合保留量、GrabCut owner数量。若没有实际freeze调用，先明确输入路径未进入，不制造一个替代reference。原check_current闭包含owner状态，若未完整保存，只能在明确的只读回放上下文中检查数组绑定/捕获时刻做组件重放，不能宣称完整原节点的所有权或时效资格已重放。

2. **冻结同一source，只对深度缺测做一对对照。** A用实际派生深度，B用同一历史物理帧的原深度；RGB、whole_mask、valid、内参、transform、plane、config、source时戳均固定，按构造契约重新生成各自明确标记的source深度/绑定摘要。不要同时重分割mask或换到缺测窗后的帧。若B建立面而A因核/owner不足失败，只能说明此组件受缺测影响；若两者都失败，按具体reason追查共同输入/几何。保持mask固定会保留上游缺测对mask的影响，故这对照不能穷尽上游因果。

3. **用完全相同reference/current输入定位后续身份瓶颈。** 对实际首拒和一个冻结的后续到达帧，各跑原appearance链路；明确分开whole-object histogram/shape、可选common-face几何、affine描述子、train-only和dense验证的结果。若第2项B产生了面，可作为“仅参考深度改变”的同一对照继续下游，仍保持当前帧/门限不变。它将区分“修复参考深度即可恢复原证明”与“面虽能建立但无纹理仍没有跨视角证明”。不注入人工纹理，不提供手工homography，不因ORB为0跳过身份检查。

这些是后续有限实验建议，均未执行。优先诊断可复用的深度有效性、source绑定、平面/owner和身份对应契约，不针对某种颜色、固定尺寸或某一候选放行。
