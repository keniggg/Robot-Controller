# 完整状态导入与零运动审计

源为 OBSPOSE-03 独立沉降第 128 步。归档仿真时钟为 0.25600000000000017 s，`mjSTATE_INTEGRATION = 8191`，向量以小端 float64 编码，SHA-256 为 `83d826086a913604d19cd64fa38e487248c291d40656c9008d514283846281cb`。两个封存来源相符。数组布局表列出全部 13 个组成部分，包括本模型长度为零的 ACT、USERDATA、PLUGIN。历史 CTRL 的零基索引为 44–51，四舍五入前的数值保存在逐槽记录中。[布局](../state_readback/state_fields.csv) · [146 槽源值与读回可用性](../state_readback/source_146_and_readback_availability.csv)

| 阶段 | 实际记录 |
|---|---|
| 新进程、新 MjData | 已创建，初始 CTRL 八个零、仿真时间 0 s；源状态文件和模型只读。 |
| 导入前 | 独立 PID、挂载与网络命名空间，seccomp 已安装，无有效 capabilities。八组 Python 和 C 回调均为空，注册插件数为 0，原生模型插件数为 0。三个标准 FD 分别指向 /dev/null 和研究日志，没有继承设备或 socket。 |
| 完整导入 | Python 调用尝试 1 次，成功返回 0 次。8 个非零 CTRL 是本次请求内容，实际进入控制槽位为 0。输入在匹配绑定签名时被拒，原生 C 入口未达是根据该异常的归因，没有附加函数跟踪器。 |
| 完整导入后的读回 | NOT_RUN。无法报告任何本轮导入后的字段匹配数或源时钟恢复值。 |
| mj_forward 后的状态 | NOT_RUN。没有新派生的 MuJoCo 接触、约束求解或 warmstart 变化记录。 |
| warmstart 重施后的状态 | NOT_RUN。无额外状态写入。 |
| 运动及通信 | mj_step、积分时间、外部执行器派发、ROS 控制消息、串口硬件命令、控制器启动、正式运动、相机曝光、推理及渲染均为零。 |

有完整的 P1 预写回执、独占尝试文件、日志和退出码 1。源归档时钟、本轮新实例时钟以及不存在的导入后时钟单独记账。逐槽 CSV 的读回值和比较栏留空，缺测不计为零或失配。[隔离检查](../restored_state/p1_isolation_before_restore.json) · [唯一调用](../restored_state/restore_attempt.json) · [零运动审计](../results/zero_motion_receipt.json) · [原始错误](../isolation/child.log)
