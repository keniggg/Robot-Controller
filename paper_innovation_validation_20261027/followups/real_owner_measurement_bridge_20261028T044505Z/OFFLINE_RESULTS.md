# 本轮必要离线结果

本轮针对新实现最终执行 8 个文件、62 个唯一应用用例与 5 个 CLI 探针，均通过；全部运行数据为 synthetic_fixture。总耗时 22.540049 秒，详见 checks/DELIVERY_RESULT.json 和每个 worker 原结果。没有重跑旧封存 200 项。

| 验证组 | 用例数 | 主要覆盖 |
|---|---:|---|
| authorization_and_binding | 10 | 默认关闭、仅开关不能授权、SHA 错误、禁止正式/synthetic owner 冒充真实、未知研究阈值不阻断量测 |
| read_semantics | 9 | 原返回和原异常对象不变、observer 失败隔离、单次资格、滤波后/cleanup 异常 |
| same_read_and_owner | 7 | 六平面独立保存、native SHA/帧身份、owner 变化、重复 bridge、原历史不 reset |
| publication | 8 | 所有组件计数、缺终态/重复/缺 begin、异步身份、故障优先、原 publisher 返回/异常 |
| writer_bounds | 6 | 包字节和队列双界、source/observer/writer 分离、child 错误/挂起、绝不自行成功封口 |
| watchdog | 6 | 无 read 的 T 截止、N 最后在途、阻塞 read/advanced、迟到返回、发布缺终态 |
| context_ingress | 6 | 原字节/定义、持续命令变化、边界读回、缺研究时钟预算和原资格不重算 |
| postflight_and_isolation | 10 | 完整窗口实际 writer tape 联检可 pass（synthetic）；未知 context 不阻止有限量测；篡改 SHA、失败 seal 拒绝、旧目录/外部访问隔离 |

5 个 CLI 探针：三个不同 cwd 加载本新副本并结构检查通过；--record 与 --enable-real 拒绝。守卫拒绝的网络/设备导入请求发生在系统调用前；内核 trace 中实际 network syscall=0，越界持久写入=0。

资源预算每轮实测。最终 affinity/effective CPU=12、load1=5.86、MemAvailable=7145584 KiB、IO some avg10=0.66；预留4核并按负载计算，实际4 workers，非沿用旧默认4。首轮负载较低采用7 workers。每 worker 与 writer 子进程设置数值库单线程、独立临时/缓存/日志目录。这里只报告离线回归资源，不冒充真实采集负载或加速率。

保留历史过程：targeted_r1 为60用例＋5探针；补齐完整窗口正向用例后单文件10用例；发布 begin/终态守恒修正后 bridge_final 为62用例＋5探针。不能将重复执行次数相加成新用例数。

bridge_final/result.json 原 success=false 原样保留：应用62项全部通过，严格汇总在3个故意 SIGKILL 的 writer 子进程中发现未返回的 readonly stat/readlink/lstat。检查终止记录后修正 parser，不忽略未知写/网络；新增7个解析器案例覆盖重入unfinished、杀停只读、未知写仍阻断、未终止仍阻断、越界写、未完成网络和 exit。第一次重审把 exit_group 的不返回误记 pending，失败回执保留于 checks/kernel_reaudit；修正后 checks/kernel_reaudit_v2 全部通过。此过程只重新解析旧 trace，没有重跑应用测试，也未放宽生产门限。

验证读写/模块/子进程完整位置见 checks/actual_io_locations.json 和 logs/actual_child_commands.json。系统 Python/numpy 已存在的 pyc 可只读加载；没有向旧封存或源码写新字节码/pytest cache。之前一次只读汇总脚本使用 Python3.8 不支持的 removesuffix 导致 AttributeError，属工具检查错误，非应用测试失败；随后按实际3.8兼容写法处理。

迁移前的软件测试通过记录与迁移后的200项离线通过记录只作为历史引用，本轮没有重跑/改写。本轮62项证明新桥接软件契约；实际设备、真实窗口、几何/创新/实物抓取均未验证。
