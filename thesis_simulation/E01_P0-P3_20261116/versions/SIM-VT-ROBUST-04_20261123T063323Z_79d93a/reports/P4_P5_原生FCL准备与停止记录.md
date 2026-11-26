# P4、P5 原生 FCL 准备与停止记录

**P4 源起点与 P5 关键构型均未运行。本轮 FCL 进程、原生查询状态行和距离结果均为 0。**

P2 的一次恢复调用在 Python 参数绑定阶段遇到 TypeError。隔离器日志显示 MuJoCo 3.2.3 的 mj_setState 参数要求可写的 float64 缓冲区，当次传入的归档视图为只读。恢复尝试次数已达本轮上限。缺少通过 P2 和 P3 的本轮八轴恢复回执，故停止于 P4 之前。即使名义指位和旧源状态已经封存，也不能把旧回执记作本轮实测。[唯一尝试](../restored_state/restore_attempt.json) · [实际错误日志](../isolation/child.log) · [退出状态](../isolation/process_exit.json)

冻结源文件已按父版 SHA-256 核对。预备代码固定为先查询 1 行本轮恢复起点，再在源点通过后查询 A、W、B 各两行。其中 N 指位来自方法 B 的参考行，S 指位须逐槽取自本轮恢复回执。三个位姿的零基索引依次为 31681、33764、36950。7 是预定行数；本轮提交 0 行。[冻结输入](../source_fcl/frozen_inputs.json) · [预备清单](../source_fcl/preparation.json) · [回执与行绑定设计](../source_snapshot/fcl_gate_and_rows.py)

冻结接口能显式报告两指对 carton 和有限工作台的四个净距、全局最近世界/自碰对及实际接触。指与安装板在全场碰撞判定的适用范围内，接口未为这两个指定对单列正距。用父版历史回执检验了逐对表的列举逻辑，得到 10 个带碰撞几何的机器人链接、3 个场景对象，共 75 个机器人相关候选对，按当时 ACM 有 45 对可参与判定。该检查仅验证处理程序能正确解释历史回执。四个当前构型均无新碰撞判定、无新实测距离。[逐对处理](../source_snapshot/fcl_pairs.py) · [未运行的原生查询](../source_snapshot/fcl_probe.py)

