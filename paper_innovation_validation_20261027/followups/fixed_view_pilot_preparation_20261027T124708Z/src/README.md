# 源码职责

`../pilot.py` 是唯一公开准备入口，只做check-only。`preflight.py`检查计划、身份、读回、部署资格与缺失状态，生成**不可执行**的 `unbound_passive_ingress_spec`；不会生成可被旧request脚本消费的确认票据。

`context_adapter.py`从已交付的原消息字节解出TF/JointState行，不创建订阅；`wire_content.py`只实现两种有界ROS1消息布局，真实type、definition、MD5和发布者绑定仍需证据。`context_checks.py`检查内容、静态有效期、动态覆盖、时间映射与连续命令；`recorded_window.py`从整段源事件导出所有read/phase/pair检查时刻，不能信任仅挑选几个“好帧”时刻。预检不能提前证明未来全窗口覆盖。

`pilot_ingress.py`的 `SyntheticPilotIngress` 是明确模拟的借用owner事件接收端，用现有PhaseJournal和PassiveSink验证新接入契约；没有ROS/SDK对象、设备读调用、运动或制动方法。接收原始输入、原资格结果、reset、stage、end、同读六平面、发布终结和连续上下文。没有绑定实际独立owner，不是可启动的真实采集程序。真实入口保持关闭，生产owner明确不允许。删除旧禁用语句无法补足绑定、上下文和排空验收。

`measurements.py`从已存事件给出read/phase wall时间及SDK已交付帧号不连续情况，保留四层计数，传输丢失无源序号时为unknown。wall包括等待/调度，模拟时间不能代表设备延迟。`SyntheticPilotIngress`内单独的TF正例是上下文算法fixture；原封存writer的context_readiness仍为unknown。真实源事件与TF时钟/owner的联合验收须调用recorded_window并提供真实完整事件；本轮只用独立合成轨迹验证该联检函数。

原 `frames.py / evidence.py / fixtures.py / passive_phases.py / recorder.py / passive_sink.py / frozen_helpers.py` 和3个vendor helper逐字节复用，旧SHA不改。新 `research_paths.py`映射当前副本和runs；不会回退旧绝对路径。原recorder的live_observer禁用保留，原滤波、几何、生产静止资格和门限未改。原v1兼容schema不用于覆盖v2“进入滤波后异常”事实。

`../sources/callpoints/` 和reference仅用于阅读来源，禁止当启动入口；其中历史代码不因被复制就获准运行。离线启动使用-I -B、只写当前runs的守卫、独立临时/缓存目录；真实接通需要新授权的新副本，不在本已封口版本上打补丁。
