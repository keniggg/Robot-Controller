# 原始 measured-face freeze 调用的追加观察

仅新 staging 草稿；没有改生产、当前 SV、运行来源清单或服务，没有运行测试/物理。

原调用在 `unknown_tabletop_perception.py:3460`。外层只捕获 `MeasuredFaceUnavailable` 后继续原全对象外观路径。旧观察器始于后续到达帧，因而不能解释为何这次可选公共面没有建立。新 hook 只包装该模块已导入的 `freeze_measured_face` 别名，在原函数调用前复制实际 source 与 bgr/whole_mask/rgb_valid；原函数仍以原对象/参数调用恰好一次，返回对象或异常对象原样交回。原外层 catch 不变。

FrozenMeasuredFaceSource 显式保存已有 raw_depth、encoding、depth_scale、intrinsics、transform、plane、config_json、source_ns/source_id、RGB/mask/depth/绑定摘要。没有调用 metric_depth、check_current、clock、features，也没有查询 TF。记录原函数和实际传入 callable 的源码引用/标识、实际 deadline、原返回摘要或异常类型/reason，并以请求回调进入的真实墙时关联请求记录。成功只记录已生成的 source/reference 摘要和 audit，不主张完整公共面分支已可重放。

沿用现有数组拷贝、后台 NPY 写入/读回核验与去重存储。8项队列和原字节总额不变，新增 freeze 最多16次、每次2条记录。请求/冻结/ACK 前奏最多5条的构造正例不依赖后台写入调度；与后续调用同 burst 溢出时只记 incomplete，不能宣称完整取证。没有在算法内增加 drain、重试、截止延长或等待。

观察器 `close` 的 sentinel enqueue 和 thread join 共享 **总2秒真实时间等待预算**，原 perception 父进程6秒等待不变。恢复函数和摘要文件磁盘写入不由该2秒等待预算硬保证，因此不宣称整个 close 必在2秒内。未封口时记录 writer_thread_alive_at_seal、unsealed_records、incomplete；返回摘要和已写摘要为冻结快照，迟到的 worker 只会更新内部运行计数，不改摘要。

旧96计数实际是满足入口条件的处理调用数，不是 unique source 帧数；新 results 增加 processed_arrival_calls，并明确旧 processed_arrival_frames 为同一历史调用计数别名，unique_source_frames 不推断。生产 timer 配置来自 /unknown_perception，当前冻结参数 detect_hz=6；process 消费 latest 后设 None，通常6秒内约36次新帧处理，原多个调用点仍可能带来早退/竞态，故不将96当作6秒必定够用的证明。超过上限继续原算法并明确 incomplete。

保留原 `install(module, output, enabled=False)`、`observe_publication` 和 `close` API；未显式启用不检查模块或改调用。新草稿14例依赖原12例的 fixture 文件；父代理需将原测试文件按其原SHA一并提供。草稿覆盖：吞掉的可选异常、异常/返回身份、默认clock、完整原参数组、原函数引用、调用前快照、拷贝/队列/次数失败、恢复别名、真实后台线程堵塞与队列满时共享等待预算和摘要不变。仅静态语法检查，测试未执行。
