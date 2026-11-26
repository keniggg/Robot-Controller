# 真实调用点准备及输入契约

下表定位的是**封存候选的代码调用点**，不是当前在用进程身份。没有连接ROS或读取设备参数，实际owner、设备serial、加载代码、epoch全部unknown。正式生产源码/启动配置/锁未接入任何本目录代码。

| 来源调用点（sources/callpoints中的只读副本） | 本轮准备的独立接收面 | 必须保存/检查 |
|---|---|---|
| camera_node既有`self.cam`，ObservedRealSenseManager.read前后 | ingress.begin/end；preflight.identity | manager/pipeline/SDK进程内owner、process实例、serial、read方法loaded identity与磁盘SHA分别记录；owner哈希不是硬件serial |
| manager._raw_frame_diagnostics、owner.raw_frames | ingress.native | color/depth各自SDK帧号、时间戳/domain/profile；原始color_native/depth_native在滤波前分存；不推算SDK内部采集总量 |
| 原_read_stage、stationary/regional事件 | 原PhaseJournal v2 + ingress.stage/reset | enter/complete/error、历史可能更新、返回是否可用、原异常/cleanup异常；进入后错误不强记未滤波，reset不抹去先前事件 |
| 原_passive_encoder_evidence / stationary provider计算结果 | ingress.gate | 原单次资格结果，不另问provider；门限及视觉anchor不改变 |
| 原complete_pair/upstream descriptor | ingress.pair + 原frames.prepare | read_id、capture_id、source_stamp、activation、SDK两流身份、owner/epoch/config、native像素SHA匹配；六平面缺一拒绝，不能处理后替原生 |
| publish worker及RGB/depth/aux API阶段 | ingress.publication（现具read层终结测试）；未来组件事件需完整桥接 | API调用与传输/观察/写入不同；not_due、replaced、failed等都保存并导致本完整性首段不足 |
| 原sdk/accepted callback、TF/TF_static观察 | context_adapter + context_checks | 原字节、定义、SHA、type/MD5、header、publisher、到达序号/时间、源序号如果真的有；没有不编造 |
| 配置/原preset baseline/边界advanced JSON | preflight.identity、configuration_boundary | 配置canonical JSON与加载字符串/原文件SHA区分；advanced原字符串字节SHA、owner/epoch/采样时刻，边界读回不等于逐帧新查询 |

六平面始终为 `color_native`、`depth_native`、`depth_aligned_unfiltered`、`depth_rectified_unfiltered`、`rgb`、`depth_processed`，每平面独立npy、metadata及hash。native表示SDK交付原生Z16，不能推断固件匹配/ISP被关闭。各平面shape、K/畸变、depth scale、align、injective rectification映射和各级滤波由同帧metadata保存；没有实际字段时保持未知，不强填历史默认值。

`source`计纳入截止前全部owner read尝试/完成/拒绝/异常和滤波阶段；`publication`计API开始/终结/失败/丢弃；`observer`计回调收到/入队/丢失；`writer`计事件及六平面写入/失败/拒绝。phase-event transport和context另列，不当作帧总数。检查received=enqueued+dropped，enqueued=written+write_errors，帧writer单独守恒。SDK编号跳变只表明已观察号码不连续，无源序号时不估算传输丢失率。

实际owner入口还需独立研究host在已有owner线程中借用observer，不另开SDK pipeline，不替换已在用manager，不调用生产节点。当前本目录没有此host实例；`prepare_attachment`只返回不可执行规格。旧candidate_ws、passive_runtime和生产camera_node均未执行。future host必须完整转发发布组件事件、源epoch/reset与观察错误，并验证延迟/在途read/排空机制；不能靠删recorder的live禁用分支接通。
