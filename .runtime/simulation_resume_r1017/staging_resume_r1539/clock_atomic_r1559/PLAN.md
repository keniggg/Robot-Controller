# 1554 时钟发布交接的有限修复对照

当前 active1521、生产源码及历史结果保持不变。本目录只准备候选与测试，由根代理统一执行。

实际致停证据是1554 `completion_source_poll/000004.json`：第五个下降动作的完成回调执行到第45次查询后，ROS前后读数均为1794655630996204736，而源monotonic已从1882.289424874增至1882.291424874。2ms差值超过原1µs映射检查。回调墙钟0.320455581秒，未耗尽30秒watchdog；源时间推进0.112秒，仍有0.388秒完成预算。三种时钟/预算不可混为“超时”。

现有AsyncTransport.advance先写内部now_ns，再更新ROS缓存。TaskClock读前者，Time.now读后者，两个赋值间允许其他线程运行。测试在原_set_rostime赋值前放一个有界事件gate，复现该交接窗口；没有运行MuJoCo或虚构实际消息、动作、夹持结果。

候选只改AsyncTransport的公开时钟读取路径：顶层rospy.get_time/get_rostime、TaskClock，以及未启用TaskClock时的源time/time_ns代理，都读取原ROS缓存getter。Time.now、rostime模块getter和既有导入别名保留原函数，本来就读取该缓存。缓存对象赋值成为单一公开源时间发布点。内部now_ns仍可先行，未宣称所有内部字段原子同步；连续两次公开调用跨越真正发布时也可以读到不同合法时刻，原ROS→mono→ROS区间检查继续处理这种情况。

advance、notify、sleep、rate、close的AST不变；真实单调/性能时钟不变。1µs映射门限、0.5秒源完成期限、30秒真实watchdog及所有运动判据不变。不是交换两次赋值，也不是放宽容差。get_time采用原ROS.to_sec转换；整数纳秒为精确契约，大epoch的不同浮点表达不增加逐位相等要求。

新测试10例：

- 同一确定性发布间隙：原实现仍触发映射异常；候选保持旧公开时间，发布完成后读取新时间。
- 两种跨秒epoch：覆盖大时间戳、Time.now模块别名、预先导入getter、顶层getter、整数TaskClock映射，以及restore=True恢复原函数。
- 无TaskClock分支的源time/time_ns代理同源，真实monotonic/perf_counter保持原函数。
- owner回退advance继续拒绝且不发布。
- 真实映射漂移、源时间回退、30秒真实停滞三个负控继续被原completion guard拒绝。
- 实际隔离子进程检查restore=False后时钟和边界保留至退出，不强行恢复已封口的TaskClock。

同时保留原test_completion_source_poll.py的25例，覆盖0.5秒/更早lease截止、晚到真值拒绝、原终态/静止条件、owner变更、无额外时间推进及原两处AST改写。合计35例，候选仅按staging来源加入测试manifest；不把既有active源码换成候选，不重复全部历史回归。

测试通过仅证明这个时钟交接契约及保守拒绝行为，不能将1554失败改成成功，也不代表补视至闭合或实时性能验收通过。后续应用与完整任务须由根代理另行冻结来源，保留1554失败和独立observer丢24条事实。
