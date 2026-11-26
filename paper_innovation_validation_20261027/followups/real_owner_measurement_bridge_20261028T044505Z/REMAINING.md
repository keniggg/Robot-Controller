# 尚未具备的真实运行条件

本轮真实分支、owner 桥、bounded writer、三段 watchdog 及采后验收已实现并离线通过；不再将这些已实现接口记成 UNKNOWN 模板。以下条件明确分阶段，不能把首次量测才能取得的证据放在永久前置门槛中。

**授权/绑定前必须解决：**

1. 用户尚未批准一次真实“只采不动”记录。默认 enabled=false，60 次／8 秒／warmup 0＋analysis 60 仍建议 pending；30＋150 仍 pending。本轮没有生成 confirmed/approved_once 票据。N/T、inflight/drain、队列界和输出必须由未来一次外部授权明确绑定，不采用测试中的数值。
2. 没有本进程里的实际独立 owner，也没有当前磁盘与加载代码的实际 pins、process instance、配置 canonical SHA/几何 activation、unknown/high_accuracy 实例证据与原单次 gate 快照。已实现同进程接口不具备跨进程提取正式 CameraNode owner 的能力；不得用生产节点填它，也不得重复打开 SDK pipeline。
3. 还没有实际发布 RGB/depth/aux callbacks 与持续 command/accepted/TF/TF_static 消息回调的接线实例。API 已实现原消息 serialize、原 bytes/definition 保存和终态转发；现场 ROS 类型/MD5/定义/发布者、所有相关 owner 方法及 helper 依赖版本仍须在未来真实实例中登记。5 个必需方法的加载/磁盘 SHA 检查不等于全部依赖已现场验证。
4. 有限资源、独立输出空间/权限、owner 唯一读线程及不与正式节点冲突的生命周期须明确。真实输出位于 picture/rgbd_upstream_sessions 的新独立会话；当前 followup 封口后不能追加运行数据。

**量测中取得、失败如实登记，不能因此永久阻断首次有限量测：**

5. 实际 SDK 帧身份、六平面、owner/epoch/资格/重置、所有阶段和发布/写入计数、边界 advanced 原字符串、初始 opaque history。advanced 缺失记 unknown，挂起触发有界失败；不伪造为已读回。实际读取/排空、ROS 消息到达与 IO 延迟仅在授权后才能量测。
6. 实际 TF frame 角色/边/版本/静态有效区间、源时钟映射/epoch/不确定度、消息内容单位与控制命令关联证据尚缺。API 保留原证据。TF age/gap、四元数容差、时钟不确定度等研究阈值没有真实依据时 null；不从原资格 0.25 秒推导，不以未来覆盖阻断当前绑定。

**采后才能决定：**

7. 有限量测字节/计数/同帧完整性与完整 TF/上下文窗口分别给结论。前者可 pass 而后者 unknown；只有都通过才写完整窗口记录 seal。缺失或超时绝不能靠挑选好帧封成功。TF/上下文缺证与未知阈值不使已经量测的原始数据凭空无效，也不提升其评价等级。
8. 本轮未验证真实 SDK/ROS 兼容性、软硬件最坏时延、跨流/控制稳定性、几何精度、标定质量、滤波泄漏、创新收益和抓取效果。没有原序列或初始历史不精确回放；不把 unknown 写为成功。

30＋150 的潜在用途仍是未来研究段设计，不通过本首段自动确认。60/8/0+60 的依据仍是上一准备版提出的短诊断窗口：约 60 次尝试可观察同读与事件完整性，8 秒是有限纳入上限，0 warmup 避免丢弃起始失败/历史信息；这些是工程建议，不是经过真实时率/收敛验证的科学样本量。若不足 60 次而由 T 正常截止，报告实际次数及 reason，不补造60。

停止条件已实现：原资格 false、owner/config/epoch 变化或 reset、源异常、发布缺项/失败、观察/写入丢失、在途/排空超时，只停止新记录纳入并报告 FAILED；绝不发送运动、制动、温度查询或控制配置变更。实际 owner 挂起不能宣称已经停机。
