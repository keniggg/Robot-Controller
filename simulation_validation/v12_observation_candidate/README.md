# V1.2 Ubuntu 观测候选｜离线验证

本目录是独立候选。现有 V1.2 方案、正式源码和配置保持原字节。没有启动入口、没有应用补丁或启动会话，不连接 Windows 服务、真机或外部网络。

[observations.patch](observations.patch) 只给隔离副本中的五份 Ubuntu 源码增加观测调用。生成器 [source_patch.py](source_patch.py) 逐文件核对原 SHA256 和唯一文本锚点，输出补丁，不写原文件。它不修改发布协议字段、捕获时戳和 2 秒原截止、调度/等待/重试规则、物理步长或原有失败处理。Windows 无源码改动。

- [runtime.py](runtime.py) 将启动、物理 owner、RGB-D 消费者和 broker 证据分别记在定容内存。热路径只保留精简元数据；封口生成独立 JSON，失败时不覆盖原异常。`read_round()` 只读取候选封存文件；对比 Ubuntu 启动与时间命名空间、同轮会话和 worker、源步号、格点与帧身份。真实时间域或关键封存缺失则不判通过。broker 的 ACK 采点是原来完成消费确认的时刻，非 HTTP 写出或 Windows 收到 ACK 的时刻。
- [evidence.py](evidence.py) 将源格点分母、Ubuntu 单调时间的延迟样本、有效交付和 ACK 分开计算。首个正式格点失败就不建立 `T0`；建立后的断流保留原 `T0`。状态字节就绪用现有序列化返回之后的单调纳秒采点；原 2 秒仍依据较早的原捕获时间。图和 CUDA 实际消费不改变验收终点。

| 用户要求 | 结果和夹具 |
|---|---|
| 就绪、实步、格点和帧关联 | 通过。合成 15 Hz/2 ms 的第 34、67 步跨格点；四份封存可回读并对齐。预就绪实步、CUDA 状态到达时效边界、错误 worker、不同时间命名空间或错误状态身份不能建立 `T0`。 |
| 状态字节就绪起点 | 通过。逐帧关联采点与原校验终点；原捕获时间仅用于 2 秒截止。单有 ACK 不会建立 `T0`，较晚 ACK 也不移动终点。 |
| 首帧失败不补建 | 通过。首实步帧恰到原 2 秒或在期限后校验均不建 `T0`；保留原异常，后续帧即使成功也不补建。后续断流保留初始窗口。 |
| 应采集但未发布 | 通过。原等待抛出的前帧超时保留，被阻塞的已跨格点仍计入分母。墙钟停滞不造格点；缺封存、缺格点/结局或溢出归为证据不足。 |
| 窗口边界与收尾 | 通过。交付取 `(T0,T0+60s]`，请求起点取 `[T0,T0+60s)`。窗内发起、窗外且早于原截止校验的只计延迟；恰到原截止也不能计入。 |

从 `.worktrees/protocol-v3-upgrade` 执行过以下离线命令；测试只使用合成时钟、合成状态、内存和临时文件。转换后的模块仅在夹具中用合成依赖测试，未调用主入口。

```bash
/usr/bin/python3 -B -m unittest -v \
  simulation_validation.v12_observation_candidate.test_v12_fixtures \
  simulation_validation.v12_observation_candidate.test_v12_runtime
git apply --check simulation_validation/v12_observation_candidate/observations.patch
```

**23 项通过。** [完整离线日志](offline_evidence/fixtures.log) · [原件、补丁、候选及测试产物 SHA256](offline_evidence/verification.json)。Python 3.8 解析、编译及补丁适用性检查通过，补丁没有被应用。夹具还验证从热路径屏蔽文件创建/打开和 fsync 时仍可采点，随后能回读封存批次；在原 flush 报错时保留同一异常对象。

**正式执行前仍缺：** 经另行授权在独立副本绑定候选的新源码清单和三轮实际会话（默认 120/2 秒策略、剩余预算、同轮 CUDA/R5 就绪及 Windows 留证），并在真实负载下核对观测开销、各进程时钟域、封口完整性及实际交付。历史旧会话不能替代，无正式性能或抓取结论。突然杀进程可能留下缺封存记录，届时只报证据不足或已记录的原失败。
