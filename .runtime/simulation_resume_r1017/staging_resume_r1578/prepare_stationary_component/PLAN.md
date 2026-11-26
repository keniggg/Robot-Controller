# 有限 PREPARE 顺序组件（准备版，尚未执行）

本组件只复现消息交接的机制，不是1599物理记录的完整回放。1599只保留了部分环境字段，未录下完整 ReferenceEvidence 和原请求字节；以下输入是可逐字节检查的固定构造输入。实际运行由根代理在已核 SSD、内核隔离、无网络/硬件的单 worker 中完成。源码1592不变，不启动物理或 ROS 服务。

使用原 virtual_execution_reference.cpp 的 C ABI 一次编译原 PhysicalReferenceRos/PhysicalReferenceContract 和既有本地ROS传输，每例新建双端 handle。没有派生 C++/伪造 pending=true。environment 输入明确是构造的已提交written/target/velocity；SDK/encoder/controller/status等采用真实ROS消息序列化并经原 subscriber 反序列化交付。此处“真实交付”指原实现确实执行消息回调，不代表硬件或 MuJoCo 测量。无新增 clock derivative：ROS时间是固定构造时间，C++ steady_clock仍真实宿主时间。

核心三个例分别冻结提交→PREPARE拒绝→交付→同请求PREPARE通过、提交→交付→首次PREPARE通过，以及纯构造的交付→提交逆序控制。逆序控制不宣称物理可发生。初始查询必须证明原端点自己计算的 stationary/pending 均为true。在两个包含不完整交接窗口的例中，只改变同word保持输出的提交戳或SDK交付戳，窗口内PREPARE必须返回 REFERENCE_PREPARE_NOT_STATIONARY；另一半交接完成后，逐字节相同的请求应由原endpoint返回 REFERENCE_PREPARED_OUTPUT_GATED，并进一步执行原hardware PREPARE。提交→交付→首次PREPARE例则应直接通过，不要求先拒绝。ID、issued、绝对deadline、epoch、owner、request_sequence不变；没有自动sleep/轮询/续期。

这里必须保留 service 层语义：physical_reference_ros.hpp 先调用 evidence()（环境按最新SDK戳与written戳计算 pending），再在PREPARE分支按原请求的source戳查保留历史、把e.sdk_stamp/e.encoder_stamp回填，最后调用core.prepare。因此同word最新消息已交付且旧样本仍保留/新鲜时，同一旧请求可以通过。不能只看core的exactstamp谓词推断旧请求必然失败。成功response仍应显示请求绑定的旧SDK戳。不存在的历史stamp和已变化的实际SDK words另行严格拒绝。

其余检查以PREPARATION精确清单为准：12个参数化负控（非零pending速度、非零controller加速度、请求word错误、实际SDK words改变、未写出、epoch错误、caller错误、期限已到、SDK501ms过期、静止窗口仅100ms、target改变、历史样本不存在）及1个PREPARE后owner改变。合计16项。每项都校验原C++明确返回码；transport/assert异常不能作为拒绝通过。速度是构造输入，不宣称真实物理运动。3样本/300ms稳定窗、500ms时效、精确word/stamp/owner和原deadline规则不变。

构建用 -MMD 保存实际包含依赖，项目native依赖必须精确匹配6份原source和5份单列冻结的gencpp头。5份生成头原本不在source1592 canonical列表，不能冒称已由它覆盖；本组件单独按原路径/SHA绑定，不生成/修改头。readelf禁止链接ROS网络传输库。Python实际import与bootstrap由既有run_isolated/audit核验，C++实际依赖及binary单列留证。

验收只证明原接口的确定性交接行为和拒绝门控；不据此修改历史结果，不代表修复已接入、完整任务通过或真机验收。后续修复需在request冻结之前建立有界的一致交接，不能把本组件中可复现的显式再次调用变成自动重试许可。
