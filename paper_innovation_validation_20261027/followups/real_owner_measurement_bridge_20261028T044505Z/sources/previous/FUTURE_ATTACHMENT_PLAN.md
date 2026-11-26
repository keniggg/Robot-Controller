# 未来接通方案，仅计划，未执行

不能删除旧 `live_observer disabled` 判断就宣布接通。当前checkpoint只提供纯检查、纯消息解码、可测试的被动事件契约，以及明确模拟的writer练习；没有可执行真实采集命令。

未来单独授权后，在新followup建立独立研究host：先冻结实际来源/加载代码与原配置，确认独立owner归属和无生产依赖；在owner线程已有read入口借用observer，通过现有阶段hook把全源事件转发到有界异步sink。所有消息由既有观察回调提供原字节、真实arrival与clock epoch，禁止重复询问资格或做第二次SDK read来填证据。录制订阅、SDK读回和设备打开均是未来新授权事项，本轮没有执行。

接通前需把本轮required hooks与实际方法位置逐项对齐，补全publication RGB/depth/aux组件、read失败/cleanup后仍保存证据、epoch/reset变化、watchdog和排空最终故障优先级；以隔离离线host替身验证所有终结路径。真实模式不允许回退simulation，callback丢失只停止记录，不能抛错替换控制返回或发运动/制动。保留初始opaque历史unknown。

先有真实TF/消息契约、配置及边界高级JSON证据与时钟预算，才可能解除“证据未知”阻断；再有用户明确确认具体N/T和一次只采不动授权，才能制作**绑定新代码SHA、新owner、新配置与新输出目录**的单次票据。check-only报告、历史确认文件、模拟fixture_only预算均不能充当该票据。真实入口/writer需在新副本实现并验证，保持旧版本只读。

记录后先核对全源守恒、同帧六平面、原始和处理后分存、上下文原字节和所有read/phase/pair时刻联合覆盖，再报告实际latency/gap及未知项。保留source cutoff和drain end，短于N、存在故障或未封口如实记载。这个首段即使完整也不证明几何或论文创新通过；30+150不会因它完成而自动确认。
