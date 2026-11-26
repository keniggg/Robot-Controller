# SDK 与上位机处理链只读分析

**P1 软件链核验通过。真实左右逐点标定及设备域仿真仍待证据。** 本次读取本地 SDK、研究用 ROS 上位机和已安装 Synria Desk 的静态程序，回放历史归档的数组求和。没有启动上位机、连接传感器或改变寄存器。

## 1. 原始字节、数组和单位

| 环节 | 核实行为 | 数据边界 | 来源 |
| --- | --- | --- | --- |
| 串口及解析 | Modbus 扩展功能码 0x42，按地址与功能码校验，数据区长度为两字节小端。压力数组由无符号 16 位小端字按传输顺序解析，CRC16 后才输出。 | SDK 从帧负载长度动态解析。设备查询以及实际历史帧分别证实本设备每侧 60 点。 | [SDK 读取与解码](/home/zhuyupei/alicia_wa_full/src/Electronic-Skin-ML/tactile_sdk/protocol/modbus_rtu.py:378) |
| 单位模式 | 设备寄存器输出类型 0 对应 ADC 数字值，1 对应设备声明的标定 mN。两种模式使用相同解析。 | 字节流和若干显示字段本身不证明当场采用模式 1。ADC 输出也可能经过设备内部处理或屏蔽。 | [模式与屏蔽 API](/home/zhuyupei/alicia_wa_full/src/Electronic-Skin-ML/tactile_sdk/api/config_api.py:88) |
| 从 ADC 到标定 mN | 官方说明支持每点最多 11 个分段线性拟合节点。SDK 可选拟合点、存取 ADC／mN 节点并触发设备标定。读取端没有主机软件 ADC→mN 的逐通道参数。 | 本机只找到一次选中拟合点的历史读回。插值越界、饱和、固件过滤、失效通道策略及当前完整设备曲线缺证据。 | [SDK 标定 API](/home/zhuyupei/alicia_wa_full/src/Electronic-Skin-ML/tactile_sdk/api/calibration_api.py:29) · [官方 SDK 标定说明](https://docs.sparklingrobo.com/docs/robo-camera/smart-skin/doc_01_t_piezo#7-标定操作) |
| 动态零点 | SDK 可请求设备归零并等待 100 ms，然后采集一份软件基线。启用软件基线时，逐点输出 max(0, 值 − 基线)，快速和标准读取都经过这一步。 | 0 既可能对应低信号，也可能来自门槛或截断。零值语义依赖设备模式和归零状态。归零选项并不能验证零点稳定性。 | [归零 API](/home/zhuyupei/alicia_wa_full/src/Electronic-Skin-ML/tactile_sdk/api/config_api.py:215) · [压力读取](/home/zhuyupei/alicia_wa_full/src/Electronic-Skin-ML/tactile_sdk/api/pressure_api.py:36) |
| SDK 总量 | PressureFrame.total_pressure 直接求当前数组之和。作为带单位的力，只有在同一板、完整有效数组且实际输出为 mN 时，才有单位换算 Σ值／1000 N。 | 对 ADC 模式求和仍为 ADC 总量。PressureFrame 字符串固定打印 mN，不能据此识别实际模式。单点面积寄存器未参与上述求和。 | [PressureFrame 实现](/home/zhuyupei/alicia_wa_full/src/Electronic-Skin-ML/tactile_sdk/models.py:61) |
| SDK CSV | 示例请求模式 1，按设备点数建列，写入主机墙钟、相对时间和原数组顺序。运行进度打印数组求和的 mN 值。 | CSV 本身没有每帧实读模式、地址或总力列。仍需同批次采集配置作为量纲证据。 | [SDK CSV 示例](/home/zhuyupei/alicia_wa_full/src/Electronic-Skin-ML/examples/05_demo_record_pressure.py:107) |

## 2. 现有应用显示与导出

**Synria Desk 1.0.4 安装包。** 在只读状态检查了实际安装的 Electron 归档与前端模块。实时趋势按从设备收到的数组求和，对非数值和负值做非负数归并。回放路径先按数值行键展开历史数组，再调用同一求和逻辑。本地趋势按运行时输出类型显示 mN 或 AD。设备点号使用数组索引加 1，地址 1 和 2 分开画图。归档可确认已实现记录、文件列表及回放请求，未执行这些请求。未取得厂家试验页面或该报告的数值导出，安装包中的前端求和只独立支持软件口径。后端是编译发布包，现有输入没有本型号对应的完整真实标定表。[安装包](</opt/Synria Desk/resources/app.asar>) · [官方上位机介绍](https://docs.sparklingrobo.com/docs/sparkling/electronic-skin)

**主项目生产力反馈页面。** 发布器在双地址模式分别读取各一整块皮肤，各自对数组做系数 0.35 的因果一阶低通，再求每侧总值和两侧合计。两侧是先后轮询，最后以主机时钟打公共发布戳。该页面总力为两侧合计 mN，并只文本展开左侧前 30 个读数，不能把它当成厂家定义的单侧 60 点全表。生产 wrapper 尝试写模式与动态零点，但异常被捕获后仍继续连接。采集验证应以另有读回的模式、有效 60 点和正确单位为准。[生产发布节点](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_flexible_grasp_supervisor/scripts/tactile_skin_node.py:67) · [生产界面](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_flexible_grasp_supervisor/gui/widgets/tactile_widget.py:66) · [生产包装层](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/tactile/tactile_sdk_wrapper.py:22)

**独立电子皮肤标定页面。** 校准采集按已读回的模式保持 ADC 和设备 mN 分开，记录地址、有效性、完整数组、求和、峰值和读完的主机时间。界面显示设备 mN 尚未做力学验收。两个厂家来源布局仅控制同一数组的屏幕位置，59／60 项的显示行有区别。色图采用该侧当帧峰值归一化。旧生产配置的 12×5 是软件网格展开，不能据此确认厂家身体坐标、毫米位置或左右装配朝向。[独立采集源码](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_flexible_grasp_supervisor/scripts/tactile_calibration_node.py:166) · [独立界面](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_flexible_grasp_supervisor/gui/widgets/tactile_calibration_widget.py:157) · [布局源码](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/alicia_flexible_grasp_supervisor/gui/widgets/tactile_array_view.py:7) · [历史布局说明](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/docs/operations/2026-11-05-tactile-calibration.md:20) · [官方相对点阵](https://docs.sparklingrobo.com/docs/robo-camera/smart-skin/products/piezoresistive#60-点感应布局)

## 3. 可追溯的历史实际证据

1. 既有只读配置记录中，左夹指为地址 2，右为地址 1。两侧分别读回 60 点、设备型号 XY001、协议 V1.1、固件 App V1.0.6、输出模式 1 和点面积寄存器 1.0 mm²。两侧选择标定模式 101。当时只读取已选拟合点 1，均为 ADC 8、目标 0 mN。左／右 AD mask 分别为 100／0。该单点读回不能重建整条设备曲线。点面积寄存器数值也不足以建立物理坐标。 [历史只读寄存器记录](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/tactile_calibration_20261110T024423Z_e982fc/device_config_readonly.json>)

2. 独立重算一个封口的历史短档案，101 条状态行中，左侧 11 份模式 1 与 49 份模式 0，右侧 101 份模式 1。161 个有效侧帧各含 60 数，归档侧总量全部精确等于同侧数组之和。左侧 ADC 总量范围 514–556，模式 1 子集中总值为 0，右侧模式 1 子集总值也为 0。历史模式片段未在同一外力与同一时刻配对，不能用于反推 ADC→mN。 [历史数组与总量记录](</home/zhuyupei/ssd_data/实验记录/Robot-Controller/ros_log/tactile_mask_restore_check_20261110T083204Z_7de252/frames.jsonl>)

3. 厂家回覆的样品 1＝左、样品 2＝右，是本次整面材料的样品身份。与上述仓库地址对应后可记录左样品→地址 2、右样品→地址 1 的工程追溯链。根据目前材料，厂家样品身份与历史固件序列号无法独立一一绑定，不能赋予该侧全部 60 点新标定。厂家整面总力单位 N 和 60 点求和定义与设备模式 1 的 SI 换算一致，厂家试验曲线仍以原始报告及其条件为准。

4. 厂家转述的无外力输出 0 和用 10 g 标准砝码做最小触发测试，应进入样品说明与未来验收条件。典型重力下 10 g 对应约 0.0981 N 的重力载荷参考。缺少原始 60 点时间序列、加载位置、夹具、零点／屏蔽配置、检测判据和重复性结果，无法给出已验证的单点或整面检测下限。±15% 声明适用于报告的 0.5–20 N 整面范围，0–0.5 N 无该精度证据。公开产品页标列的通用规格与本批样品试验应分别引用。 [官方产品规格](https://docs.sparklingrobo.com/docs/robo-camera/smart-skin/products/piezoresistive#性能参数)

## 4. 方法和验收边界

可用于下一步只读离线复核的是双侧同单位 60 数数组、真实读回模式、分侧求和、单位换算及归零状态说明。需要新的独立证据来支持当前每块设备的完整标定参数、安装坐标、逐点加载响应、跨位置可加性、0–0.5 N 定量验证、重复性和非线性物理测力。SDK 文档列出的出厂标定 CSV 文件未在当前两份本地代码树和可读候选文件中查到。SDK 的示例 10 会写入拟合点选择寄存器，本轮未执行。报告未启用皮肤力控制，也未赋予仿真逐点真实标定标签。 [示例 10 选择操作](/home/zhuyupei/alicia_wa_full/src/Electronic-Skin-ML/examples/10_demo_read_calibration.py:35)

每个已核对源文件的 SHA256、前端归档成员哈希和历史重算统计保存于 p1_sdk_source_audit.json。复现脚本仅执行静态读文件和历史求和。
