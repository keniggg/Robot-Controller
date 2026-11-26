1510 的两次实测冻结已经返回 `FrozenMeasuredFace`，保存的六条外观返回都走 `ORIGINAL_HISTOGRAM_PASS`，`fallback_attempted=false`。这证明两行 None 修复让共同面参考进入真实调用链，但还没有验证共同面身份回退成功。本文只分析这十份固定记录和对应源码；不代表捕获全集或 1510 最终验收结果。证据逐文件 SHA256 见 [FALLBACK_SCOPE.json](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime/simulation_resume_r1017/staging_resume_r1499/production_patch_readiness/FALLBACK_SCOPE.json)。

两次冻结的实际证据：

| 项目 | 第一次 | 第二次 |
|---|---:|---:|
| 输入 / 返回记录 | 0002 / 0003 | 0047 / 0048 |
| 实测平面像素 | 1892 | 2023 |
| 硬核像素 | 1203 | 1332 |
| 面部 RGB 掩模像素 | 3248 | 3322 |
| 平面拟合 RMS | 0.03435 mm | 0.03059 mm |
| 实际返回为空 | false | false |
| 预计算参考特征对象 | true | true |
| 预计算固定训练样本成功 | **false** | **false** |

返回记录保留了 `source_is_actual_input=true`、无异常和原函数单次调用；实际回调来源均为 e24 候选，实际冻结函数为 d92f 源码。两次 RGB 面掩模也含未知深度区域的 RGB 像素，审计明确标记了这一点；深度本身未补填。平面拟合成功不能等同于整个掩模都由实测深度支持，更不能等同于身份成立。

补视后保存的 0061、0070、0082 返回中，颜色距离约 0.09805、轮廓距离约 0.07473、色度距离约 0.06678，原上限为 0.4。源码在颜色检查通过时立即返回，所以本次没有调用共同面匹配或密集纹理验收；它们没有作为通过普通颜色判断的前提。见 [observation_appearance.py](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_grasp_modes/src/alicia_grasp_modes/observation_appearance.py:120)。

共同面可用之后，原回退成功仍需要以下真实证据：

1. **真正进入回退分支。** 同一份绑定的参考与当前输入自然出现颜色距离大于 0.4，同时轮廓、色度距离不超过 0.4；参考直方图及轮廓未更换，owner/source 检查有效，仍在调用者给定的绝对截止内。共同面分支还需要当前帧的真实深度、内参、变换、支持平面和相同配置。缓存命中也重新核验身份与时间，不延长预算。
2. **跨视角几何与图像对应成立。** 当前面由自己的 RGB-D 提取；本次配置要求平面法线变化不超过 4°、双向点面最大距离不超过 7 mm。之后参考与当前面都必须有 ORB 描述子，双向 0.75 比率筛选后至少有 4 个互相一致的匹配，并产生有限的仿射初值。存在平面不能代替这些对应证据。见 [observation_measured_face.py](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_grasp_modes/src/alicia_grasp_modes/observation_measured_face.py:257)。
3. **固定训练集可用。** 参考先独立选取纹理格：7×7 腐蚀后的内部区域按 8×8 分格，每格至少 25 个有效像素且灰度标准差至少 10。训练只使用其中偶数格内固定的 4×4 子区，至少 100 个源样本；经当前掩模、有效区及有界优化域筛选后也至少 100 个。只用训练样本拟合，不用留出分数挑模型。见 [arrival_dense_identity.py](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_grasp_modes/src/alicia_grasp_modes/arrival_dense_identity.py:100) 和 [arrival_train_only_proposal.py](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_grasp_modes/src/alicia_grasp_modes/arrival_train_only_proposal.py:20)。
4. **独立留出纹理通过。** 仿射/掩模前后向 IoU 至少 0.8、双方保留比例至少 0.85；去除训练/优化使用过的当前像素及重复映射之后，训练和留出各至少 100 对像素，预选留出格至少 16 个。最终至少观察 16 个留出格，合格格覆盖至少 3 个象限、数量至少为预选留出格的一半；格内 NCC 至少 0.7，整体留出 NCC 至少 0.65，归一化 RMSE 不超过 0.8，光度增益在 [0.5, 2]。有限数值、来源、形状与色度检查继续保留。成功才产生 `COMMON_MEASURED_FACE_DENSE_CORROBORATED`。见 [arrival_dense_identity.py](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_grasp_modes/src/alicia_grasp_modes/arrival_dense_identity.py:298)。

当前还有一个明确的潜在阻塞，属于**源码推导，尚未执行到该失败分支**：两次 `source_training_samples_precomputed=false` 对应 `FrozenTrainingSource` 抛出 `TrainingProposalUnavailable`；该构造路径唯一的这类异常是固定源训练像素少于 100。若这两个不可变参考后来进入共同面回退并通过更早的平面/ORB/仿射检查，`frozen_training=None` 会在同一参考上重算相同 `_samples`，仍将得到 `insufficient_fixed_train_samples`。延长等待不会增加该参考的纹理样本。见 [冻结处](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_grasp_modes/src/alicia_grasp_modes/observation_measured_face.py:225) 和 [再次取样处](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_grasp_modes/src/alicia_grasp_modes/arrival_train_only_proposal.py:165)。

因此此路径仍受弱纹理、可用面面积、描述子以及匹配分布限制，不能因为 None 已修复就认定可覆盖弱纹理物体。另一方面，`immutable_source_features_precomputed=true` 只表示构造了特征对象，允许内部 `descriptors=None`。本轮记录未保存共同面的描述子数量、纹理格数量或训练像素数量，不能据此说 ORB 为 0，也不能把训练不足进一步归因于纯色而排除面积/遮挡等因素。外观记录里的 `features=null` 是另一个整物体参考的延迟缓存，不是共同面 ORB 的测量。记录范围见 [arrival_input_capture.py](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/simulation_validation/arrival_input_capture.py:107)。

下一步建议限定为两个层次，均尚未执行：

- 先对 0002、0047 已保存的两份实际冻结输入做有限组件验证，校验原始数组、来源和算法 SHA 后，用原字节重建同一参考，记录 ORB 点/描述子数量、纹理格奇偶分布和固定训练样本数量，并核对参考 digest、掩模及审计与实际返回一致。若重建不一致，应先定位重放环境差异。该工作只补足观测和验证上述负例推导，不代表完整任务、真实时间截止或真机验收。
- 若要声明共同面回退通过，需要一对预先固定、真实采集或真实渲染且自然触发“只因颜色拒绝”的参考/当前帧。保留所有真实字节、来源、owner、截止、几何和留出指标，得到实际 `COMMON_MEASURED_FACE_DENSE_CORROBORATED`；同时保留纹理不足与错误来源等拒绝对照。现有这六条普通通过记录不能充作该正例；没有这样的输入时应明确保留未验状态。后续若另立场景对照，先固定场景/材质/照明再渲染，不能涂改已采集 RGB、伪造描述子或降低门限制造通过。

共同面证据只补充外观身份；完整当前几何、碰撞、轨迹、执行反馈和接触检查仍单独执行。此分析没有改动算法、生产源码、门限或服务，没有启动物理/硬件，没有把以前的失败统一归因于 None，也没有把本轮普通颜色通过写成回退成功。
