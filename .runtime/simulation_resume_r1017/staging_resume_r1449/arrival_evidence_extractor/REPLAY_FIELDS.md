# 等待实际证据后的纯计算重放字段

下面仅是字段清单和选择原则，没有执行算法。新运行可能选择不同补视姿态或直接成功；按实得记录选择有限case，不强制候选、重造mask或暗换场景来追求复现失败。

## 每个原freeze必须有

- 同一freeze_call_index的input/return record及SHA，原type/message或原返回summary，request_callback_entered_wall_ns关联的原请求记录。
- bgr、whole_mask、rgb_valid的实际dtype/shape、NPY SHA、C顺序字节SHA及原strides/writeable描述。不能用近邻帧或重分割mask替代。
- FrozenMeasuredFaceSource原始raw_depth、encoding、depth_scale、intrinsics、transform、plane、config_json、source_ns/source_id、RGB/mask/depth/绑定摘要。用原构造契约重建时必须与实际摘要逐项匹配，不能只匹配时戳。
- 原freeze函数及其check_current/clock的实际源码引用、deadline_monotonic；premotion调用的实际墙时记录只能用于开销分析，不能自动当作源时。
- 固定1471源码、原configuration与完整性/errors。若输入或返回缺失，则case不具备该调用的完整组件重放条件。

## 每个arrival/matcher case还需要

- 对应source record：实际RGB-D消息字节、原请求、真实pair timing，以及frame_index/source_ns；这些只引用保存，不在摘要中倾倒。
- observe输入：segmentation的Config/Candidate/Segmentation字段、anchor/last、支持plane、minimum_quality（原observer未单独保存该值时从准确运行配置读取，不能猜默认值）、depth/intrinsics/transform、rgb_valid、原histogram/contour、appearance_reference。
- 同一source的appearance_input/return：精确rgb/mask/valid、原histogram/contour、reference摘要/已创建features、deadline与原result/evidence。可由同次observe的depth/K/T/plane/config重建measured_face_frame，不使用世界真值。
- actual feedback与transform返回记录用于证明本轮用了什么；它们不自动重建node内部所有权。若要重放三帧资格状态，需要请求起点后的完整有序observe调用和样本状态；单个confirmed=False不是失败，更不是3帧结果。
- 原perception runtime中的OpenCV/NumPy版本/文件、线程数及数值环境；保持算法来源和依赖一致。冻结原面成功结果目前只保存摘要，不包含全部affine/training对象；需要由原freeze函数对其exact输入正常建立，并核对reference摘要，不能由observer额外预计算。

## 未完整捕获、不能冒充原样重现的部分

- `check_source_freeze`闭包里的node/ref对象身份、generation/epoch、锁顺序、actuation bootstrap、live lease/parent ownership、reference替换/pose invalidation等状态。
- 每次clock调用瞬间的now_ns与并发物理推进/消息调度。TaskClock的配置只给映射：`monotonic_origin_ns + now_ns - source_epoch_ns`。原deadline保留了数值，但observer的perf_counter_ns不是该源clock，premotion source_ns也不等于冻结调用时的current now_ns。
- 完整ROS/driver、TF/反馈接收过程及跨线程竞争，未必能由单个函数输入和消息摘要复原。
- matcher上下文的可选station字段/完整owner闭包没有全部存入appearance_input；遇到相应分支时先列缺失，不能静默补成普通far-field默认上下文。

因此可以准备明确标注的“固定数据纯计算组件”重放：原几何/图像函数仍使用原门限，回放上下文负责验证冻结输入摘要，时间/owner替代项单列；不能称已经重放原节点所有权/时效资格或完成任务。不得为让纯计算返回成功而放松原数字门限或人工提供homography。

## 有限case优先级

1. 首个实际被捕获的premotion freeze调用：读原reason并在完整输入条件下重放该组件。若本轮没有调用，就报告未进入，不构造替代调用。
2. 同一source的派生缺测depth与原depth一对：只变depth及其应变绑定摘要，保持RGB/mask/valid/TF/plane/config。先验证同源原始depth确实对应精确物理帧；不同时重分割。
3. 首个实际matcher拒绝和最多一个冻结的后续帧：原appearance链路区分whole-object颜色、common-face几何、对应、train/dense。若没有拒绝，保留实际通过/无该事件结果，不新增搜索。

历史对照进一步限制解释：A1394 reference frame515无缺测；B1414 frame437仍有缺测但成功；1464 frame395有缺测且身份拒绝，故缺测本身不是充分失败原因。A1394与1464的reference位姿仅差约1.768mm/1.374°，arrival实际相机位姿却差约84.681mm/100.950°，且mask不同。不能把1464直接归因于codec或单一深度因素。历史资料引用见PREPARATION.json，新的exactcase按实际捕获选取。
