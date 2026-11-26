# 同帧 NPZ 复用候选（仅草稿，未应用/未执行）

补丁目标仅为 `simulation_validation/sensor_stream.py`、`live_telemetry.py`，另附构造文件契约测试 `test_sensor_npz_reuse.py`。工作树、SSD、服务、物理任务与 Windows 均未改动。只做 AST 语法检查，不代表 pytest、功能、性能或完整任务通过。

## 实际接入与默认路径

`PipelinedCamera` 的一个在途曝光通过 `SensorProcess` 进入子解释器，子端调用 `CameraTelemetry.update`。真正的 public→fault→derived 在同一个 CameraTelemetry.update 中依次执行。seal 不跨 IPC，也不进入算法 packet、Windows 请求、模型或物理数据。

新接口：

```python
public_seal = public.append(packet, simulation_time=t, cycle=0,
                            frame_index=i, seal=True)
derived_packet = original_fault.apply(packet, i)
derived.append(derived_packet, simulation_time=t, cycle=0,
               frame_index=i, reuse_from=public_seal)
```

- `seal=False, reuse_from=None` 为默认：返回仍是 None；原压缩、SHA、metadata、一次 load_packet、index 写入及拒绝检查仍执行。默认 metrics 不新增字段。`load_stream` 在草稿中逐字保持原样。
- live_telemetry 仅在 fault 开启时给 public opt-in seal；无 fault 时仍用普通 append。None 光学包仍分别留原 rejection，既不生成 seal 也不制造 NPZ。
- seal 在原 load_packet 成功、独立 index 写入、count/last_time 更新后才发出；仅最近一次 source append 的 seal 有效。新 source append 或拒绝帧使旧 seal 失效。
- seal 直接保留原 load_packet 已返回的数组对象，设为只读；没有第二次解码或另做全数组副本。原 live packet 数组不受影响。新增持有时间延长至下次 public append，额外常驻量最多一个 source 帧的原解码数组。
- C 连续数组用 `memoryview(...).cast('B')` 做逐字节比较，不调用 tobytes。非 C 连续输入需要单数组的临时连续化副本；此开销应计入候选服务时间。

## 放行/回退/拒绝边界

先确认 token 为内部 `_FrameSeal`、属于仍当前的 SensorStream、路径规范且为普通文件、source metadata/NPZ SHA 未变；文件 identity 包括 dev/ino/size/mtime。源失效、旧 seal、目录替换/symlink等直接报错，不换源、不重试、不自动压缩掩盖证据变化。

复用要求 original frame index、cycle 的整数身份、simulation_time、完整传感器 metadata（仅排除由 append 更新的 archive SHA）相等，且五个 allowlist 数组的 dtype、shape、C 字节均相等。相同画面但不同 stamp/sequence/frame 不链接；它们仍按原规则编码实际传入包。非法 run/time、数组、标定等由原检查继续拒绝。

仅明确的 EXDEV/EPERM/EACCES/ENOSYS/EOPNOTSUPP 链接失败、且没有生成任何目标时回退原编码。目标已存在、源消失、空间错误等继续抛出。link 成功后再核源/目标 inode/stat；派生原有 SHA 结果必须等于封口 archive SHA，才写自己的 metadata 并执行原 load_packet。link 后源变化的测试必须实际触发拒绝。

public/derived 的 metadata 和 index 文件仍各自生成；fault receipt 仍由原 SensorFault.apply 生成，未改 allowlist 或算法消费路径。仅派生 NPZ 与同帧 public NPZ 共用 inode。可选 metrics 仅累计完成 append 的复用尝试/复用/原编码回退数，不把中途失败统计为成功。

## 需要审阅的局限

1. seal 是**进程内私有能力对象**，不是来自网络/JSON/历史文件的可信声明，也不是对任意恶意 Python 代码的安全边界。fault 只接收原 packet，从不接收 seal。不能增加“从任意 path 直接构造 seal”的捷径。
2. 当前未额外改 index schema 或写逐帧复用审计文件；真实 NPZ SHA 和各独立 metadata/index 引用继续存在，测试用真实 dev/ino 证明复用。若正式计划要求逐帧 provenance，应由 root 明确冻结其格式，不在本草稿偷偷新增。
3. 原 append 失败本就可能留下未进 index 的半成品目录；新失败也不删除未知文件、不发布完成 index。任务应保留实际错误及 partial 状态，不能把遗留目录当作成功。
4. hardlink 依赖原始档案的单写入者、写后不可改契约；没有更改文件权限/immutable flags。外部进程在成功返回后任意改写文件仍会破坏证据，与现有 write-once 所有权契约一样需要禁止。源/链接前后及原读回检查没有被省略。
5. source SHA/metadata 重核、seal bookkeeping、额外一帧持有量与非连续输入临时拷贝均有成本。此前 A/B 方案把公共源准备排除出“派生 append”计时；这只能得到派生组件增量。必须**另列普通 public append 与 seal=True public append 的新增成本/内存**，再报告组件净收益，不能仅用派生节省冒充任务收益。
6. 历史档案不能直接伪造 token。有限离线验证应先读回5对冻结输入，然后在 `/tmp` 用原 append(seal=True) 建立同帧合法 public seal；其 source 数组/metadata 必须与冻结输入相同，生成成本另列。40次 measured/10次warmup、原容量/时间上限与顺序平衡继续适用，不能为了获得 token 绕开原检查。
7. 草稿测试使用实际 SensorStream/load_packet/SensorFault，但仍是构造数据文件契约测试，不是原始 RGB-D 光学、源真实物理、任务闭合或完整输入 A/B 的验收。这里只 AST 解析，所有测试均未执行。

测试草稿覆盖：默认 None/metrics；原 load_packet 返回数组对象直接被 seal 保留且每 append 仍只读回一次；真实 SensorFault inactive 交接及独立 receipt；五数组任一单字节变化；不同 stamp/sequence/frame；dtype/shape/符号零；过期 seal；源 SHA/路径变化；EXDEV 回退；link 后实际源变化；已有目标不覆盖。尚须 root 审阅后按冻结计划补齐/执行实际5对历史输入、不同 camera/cycle/run 的原拒绝边界与全量必要回归。
