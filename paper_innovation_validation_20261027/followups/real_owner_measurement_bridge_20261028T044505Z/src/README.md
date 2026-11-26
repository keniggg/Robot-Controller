# 源码说明（独立研究；真实默认关闭）

`research_host.bind_live` 是真实输入分支。它消费外部审批对象、真实已有 owner、真实配置、原单次 gate 快照和明确 publisher callbacks。输入符合授权/身份/原资格契约时返回可调用的 ResearchHost；不会把未来 TF 窗口和待测研究阈值作为永久前置条件。没有 SDK/ROS 构造器或启动设备的旁路。

| 文件 | 作用 |
|---|---|
| bridge_contract.py | 默认关闭、外部一次授权、来源/配置/源码 SHA、唯一输出和有界资源契约 |
| owner_binding.py | 原 owner 的 read、阶段、SDK 原生帧、原 gate、epoch/reset 观察；保存原返回对象/异常对象 |
| research_host.py | 同进程实际绑定、单 owner 线程驱动或由原 owner 线程调用、分组件发布、上下文接收 |
| measurement_bridge.py | 全源事件、同读六平面、边界高级参数、发布终态、截止/在途/排空状态机 |
| wire_packet.py / async_writer.py / writer_process.py | 脱离 SDK handle 的字节/数组、条数/字节双界队列、独立写进程、确认和失败回执 |
| context_from_tape.py / postflight.py | 从写入的原字节和定义推导上下文，再做完整窗口及计数/SHA联检 |
| frames / evidence / passive_phases / context_* / recorded_window / measurements / vendor | 复用旧封存纯能力；旧 SHA 与副本映射保留 |

`sources/callpoints` 仅作为冻结调用点证据，不导入 camera_node 或服务入口。测试载入本目录的纯模块；不会借助旧工作目录/sys.path 回退。源码文档与 runs/README 的运行记录分开。

对源码进行任何后续更改都会使真实 Permit 的 source_tree_digest 不匹配，必须在新的 followup 重新冻结；不得改已封口副本来启用入口。
