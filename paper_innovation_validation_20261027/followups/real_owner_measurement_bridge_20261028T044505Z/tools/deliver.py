"""Build provenance, reviewable documentation, then seal this new followup only.

No device, ROS, service entrypoint, subprocess, or network access. Existing
experiment/test evidence is read only. A seal is not a real measurement receipt.
"""
from pathlib import Path
import sys
sys.dont_write_bytecode=True
sys.excepthook=lambda t,v,b: print(t.__name__+': '+str(v),file=sys.stderr)
F=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(F/'tools'),str(F/'src')]
import offline_guard
offline_guard.install(F)
import ast,datetime,difflib,hashlib,json,os,shlex
ROOT=F.parents[1]
OLD=F.parent/'fixed_view_pilot_preparation_20261027T124708Z'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(p,x):p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(x,ensure_ascii=False,indent=2)+'\n')
def doc(name,text):
    p=F/name;p.parent.mkdir(parents=True,exist_ok=True);p.write_text(text.strip()+'\n')
def now():return datetime.datetime.now(datetime.timezone.utc).isoformat()
def preserve():
    before=json.loads((F/'checks/history_before.json').read_text());differences=[]
    current={str(p) for p in ROOT.rglob('*') if F not in p.parents and p.is_file()}
    for path,row in before.items():
        p=Path(path)
        if not p.is_file():differences.append(dict(path=path,reason='missing'));continue
        s=p.stat();actual=dict(sha256=sha(p),bytes=s.st_size,identity=[s.st_dev,s.st_ino,s.st_mtime_ns,s.st_ctime_ns])
        if actual!=row:differences.append(dict(path=path,before=row,after=actual))
    production=[]
    for row in json.loads((F/'checks/production_before.json').read_text()):
        h=sha(Path(row['path']));production.append(dict(row,after_sha256=h,unchanged=h==row['sha256']))
    a=json.loads((F/'checks/root_agents_before.json').read_text());agents_same=sha(Path(a['path']))==a['sha256']
    extra=sorted(current-set(before));result=dict(checked_at=now(),old_research_files=len(before),old_research_differences=differences,
        unexpected_old_tree_additions=extra,production_file_count=len(production),production_files=production,root_agents_unchanged=agents_same,
        scope='all pre-existing research files by bytes and dev/inode/mtime/ctime; finite 35 production reference files, not full dynamic production graph',
        success=not differences and not extra and all(r['unchanged'] for r in production) and agents_same)
    return result
def active_files():
    paths=[F/'host.py',F/'config/live.defaults.json',F/'src/reuse_mapping.json']
    for d in ('src','tools','tests'):paths+=list((F/d).rglob('*.py'))
    return sorted(set(paths))
def build():
    if (F/'SEALED.json').exists():raise RuntimeError('already sealed')
    preservation=preserve();save(F/'checks/preservation_after.json',preservation)
    if not preservation['success']:raise RuntimeError('old provenance differs; do not seal')
    r=json.loads((F/'runs/bridge_final/result.json').read_text())
    a=json.loads((F/'checks/kernel_reaudit_v2/result.json').read_text())
    assert a['success'] and r['tests']==62 and r['unique_ids']
    workers=[];origins={};checked={}
    for p in sorted((F/'runs/bridge_final').glob('test_*/result.json')):
        w=json.loads(p.read_text());assert w['success'] and not w['skipped'];assert w['source_kind']=='synthetic_fixture'
        for name,h in w['source_sha256'].items():assert sha(F/name)==h,name;checked[name]=h
        for name,path in w['module_origins'].items():
            assert F in Path(path).parents,(name,path)
            origins.setdefault(name,set()).add(path)
        workers.append(dict(file=w['test_file'],tests=w['tests'],elapsed_sec=w['elapsed_sec'],max_rss_kib=w['max_rss_kib'],cwd=w['cwd']))
    assert sum(w['tests'] for w in workers)==62
    parse=[]
    for p in active_files():
        if p.suffix=='.py':ast.parse(p.read_text(),filename=str(p));parse.append(str(p))
    defaults=json.loads((F/'config/live.defaults.json').read_text());assert defaults['enabled'] is False
    assert defaults['proposal']['status']=='pending' and defaults['thirty_plus_150_status']=='pending'
    assert not list((F/'src').rglob('__pycache__')) and not list((F/'tests').rglob('__pycache__'))
    # Original hashes remain in this mapping even for adapted copies.
    oldmap=json.loads((F/'sources/path_mapping.json').read_text())['entries']
    bynew={row['copy']:row for row in oldmap}
    bynew[str(F/'src/research_paths.py')]=dict(original=str(OLD/'src/research_paths.py'),sha256=sha(OLD/'src/research_paths.py'),role='relative_mapping_reused')
    mappings=[];patch=[]
    for p in active_files():
        rel=str(p.relative_to(F));row=bynew.get(str(p));old=Path(row['original']) if row else None
        oldh=sha(old) if old else None;newh=sha(p)
        mappings.append(dict(new_absolute_path=str(p),new_sha256=newh,old_absolute_path=str(old) if old else None,
            old_sha256=oldh,classification='new' if old is None else 'unchanged_reuse' if oldh==newh else 'adapted_copy'))
        if oldh!=newh:
            oldlines=old.read_text().splitlines(True) if old else []
            patch+=list(difflib.unified_diff(oldlines,p.read_text().splitlines(True),fromfile=str(old) if old else '/dev/null',tofile=str(p)))
    save(F/'sources/final_path_mapping.json',dict(previous_followup=str(OLD),new_followup=str(F),files=mappings,
        historical_manifest_sha256=sha(OLD/'SHA256SUMS'),source_mapping_preserves_old_paths_and_hashes=True))
    doc('diffs/SOURCE.diff',''.join(patch))
    review=[]
    for p in sorted((F/'sources/before_final_review').glob('*.py')):
        target=(F/'tools'/p.name) if p.name=='syscall_audit.py' else (F/'tests'/p.name) if p.name.startswith('test_') else (F/'src'/p.name)
        if target.exists():review+=list(difflib.unified_diff(p.read_text().splitlines(True),target.read_text().splitlines(True),fromfile=str(p),tofile=str(target)))
    doc('diffs/FINAL_REVIEW.diff',''.join(review))
    instruction_paths=[ROOT.parent/'AGENTS.md',ROOT/'AGENTS.md',ROOT/'TASK_SCOPE.md',ROOT/'PRODUCTION_EXCLUSION.md',F/'AGENTS.md',OLD/'AGENTS.md']
    instructions=[]
    for i,p in enumerate(instruction_paths):
        q=F/'sources/instructions'/('%02d_'%i+p.name);q.parent.mkdir(parents=True,exist_ok=True);q.write_bytes(p.read_bytes())
        instructions.append(dict(original=str(p),copy=str(q),sha256=sha(p)))
    save(F/'sources/instructions.json',dict(files=instructions,note='latest user code-only request supersedes historical current-turn path-only limitation; no production/device authorization'))
    reads=set();writes=set();mutations=set();executables=set();commands=[]
    for label in ('targeted_r1','full_window_targeted','bridge_final'):
        rr=json.loads((F/'runs'/label/'result.json').read_text())
        for c in rr['commands']:
            x=c['audit'];reads.update(x['read_open_paths']);writes.update(x['write_paths']);mutations.update(x['mutation_paths'])
            executables.update(e['executable'] for e in x['actual_execs'])
            commands.append({k:c[k] for k in ('name','argv','cwd','returncode','expected_returncode','elapsed_sec','trace','stdout','stderr')})
    save(F/'checks/actual_io_locations.json',dict(read_open_paths=sorted(reads),write_paths=sorted(writes),mutation_paths=sorted(mutations),executables=sorted(executables),
        module_origins={k:sorted(v) for k,v in origins.items()},scope='all traced targeted workers, CLI probes and writer children; reads include system Python/numpy existing pyc, no new bytecode writes; temporary removed paths also retained'))
    save(F/'logs/actual_child_commands.json',dict(commands=commands))
    doc('logs/actual_child_commands.txt','\n\n'.join('cwd='+c['cwd']+'\n'+shlex.join(c['argv'])+'\nexit='+str(c['returncode']) for c in commands))
    from bridge_contract import source_digest
    summary=dict(completed_at=now(),new_application_tests=62,cli_probes=5,audit_parser_cases=7,application_elapsed_sec=r['elapsed_sec'],workers=r['workers'],
        worker_results=workers,unique_ids=r['ids'],current_tested_source_sha256=checked,source_tree_digest=source_digest(),
        original_round_summary_success=r['success'],reason_for_original_false='three readonly syscalls interrupted by deliberate writer SIGKILL; original strict parser left pending entries',
        corrected_kernel_audit=str(F/'checks/kernel_reaudit_v2/result.json'),offline_success=True,old_200_rerun=False,
        model_calls=0,stage2_calls=0,grasp_evaluation_calls=0,device_connections=0,real_device_validation=False,
        ast_parsed_files=parse,preservation=str(F/'checks/preservation_after.json'),origin='synthetic_fixture')
    save(F/'checks/DELIVERY_RESULT.json',summary)
    generate_docs(summary)
    print(json.dumps(dict(build='complete',tests=62,probes=5,parser_cases=7,preserved=preservation['old_research_files'],production_reference_files=preservation['production_file_count'])))

def generate_docs(summary):
    doc('README.md',f'''# 真实 owner 量测桥：独立研究代码交付

已实现可接收真实数据的 `src/research_host.py::bind_live`、实际 owner 方法桥、六平面同读记录、有界异步 writer、纳入截止／在途收尾／排空 watchdog，以及独立采后验收。真实分支要求外部一次授权和同进程已有的独立研究 owner，代码并非永久 ready=false，也不靠删除旧禁用语句接通。

本轮只做代码和离线验证。没有真实 owner 实例、设备连接、ROS 订阅或真实记录；`config/live.defaults.json` 的 enabled=false。60 次／8 秒／0+60 和 30+150 均 pending，未生成 confirmed/approved_once 真实票据。

当前目录：`{F}`。目录名使用实际 UTC 2026-10-28，工作站 America/Los_Angeles 仍为 2026-10-27。所有新增写入在本目录，未来另行授权的独立 RGB-D 运行输出按既有约定放 picture/rgbd_upstream_sessions 的新会话。

- 真实入口与接入契约：[REAL_BRANCH.md](REAL_BRANCH.md)、[src/README.md](src/README.md)。
- 调用点、原始来源及六平面：[CALLPOINT_MAP.md](CALLPOINT_MAP.md)、[sources/final_path_mapping.json](sources/final_path_mapping.json)。
- 截止、收尾、失败优先及计数：[LIFECYCLE_AND_COUNTS.md](LIFECYCLE_AND_COUNTS.md)。
- 分阶段阻断与仍待确认内容：[REMAINING.md](REMAINING.md)。
- 运行结果和命令：[runs/README.md](runs/README.md)、[OFFLINE_RESULTS.md](OFFLINE_RESULTS.md)、[logs/COMMANDS.md](logs/COMMANDS.md)。
- 全部新增文件绝对地址见 `ALL_NEW_FILES.txt`；源码差异见 `diffs/SOURCE.diff` 和 `diffs/FINAL_REVIEW.diff`；SHA 见 `SOURCE_SHA256SUMS`、`SHA256SUMS` 及各自 .sha256，封口见 `SEALED.json`。

最终实现的 62 个新用例、5 个 CLI 探针通过，应用测试耗时 {summary['application_elapsed_sec']:.6f} 秒。原日志核验经 7 个解析器用例修正后通过；保留所有原失败汇总，不覆盖。旧封存 200 项未重跑。旧研究 3456 文件及有限审查的 35 个生产参考文件核验未改，详见 checks/preservation_after.json；这不是对所有在用进程动态加载图的证明。

正式抓取不得使用本研究方法或依赖论文研究、交接指令、新实验记录、补充资料目录；继续原方法和原补充视角流程。此约定是范围限制，不是已部署的文件访问拦截器。没有改生产源码、参数、门限、运行锁或控制逻辑。模型／Stage2／抓取评价新增调用均为 0。

历史迁移前软件通过、迁移后离线通过、本轮桥接离线通过各自保留来源；真实设备、几何、创新效果与实物抓取均未验证。本次封口后停止，不运行真实入口。
''')
    doc('src/README.md','''# 源码说明（独立研究；真实默认关闭）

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
''')
    doc('REAL_BRANCH.md',f'''# 真实分支及未来同进程接入

此文件说明已实现 API，下面的接入示例本轮未执行，不是采集授权或 confirmed 票据。真实代码链：

`authorize_live → OwnerBinding → ResearchHost/MeasurementBridge → AsyncWriter(origin=live_observer) → writer_process → postflight`

这个链可以接收实际 owner.read() 交付的 SDK 数据和实际消息对象。只有离线测试调用 offline_test_permit，且强制 synthetic_fixture + 外部访问守卫；不能拿 FixtureOwner 改名为 live_observer。

| 阶段 | 实施条件与现有 API | 不应提前要求 |
|---|---|---|
| 授权前文件检查 | host.py --check-only；检查结构、来源、默认关闭、待确认计划 | 尚不存在的未来记录窗口、未知研究延迟阈值 |
| 授权与实际绑定 | authorize_live 消费外部 approved_once、未过期、exact plan SHA、owner/config/source SHA、N/T/在途/排空/资源界和唯一新输出；bind_live 检查实际加载方法及原 gate 快照 | 已完成本次采后验收 |
| 有限量测 | 给定既有 owner；逐次只调用一次 read；源/发布/上下文事件入队；watchdog 独立截止及收尾 | 先证明研究创新或有完整 TF 覆盖 |
| 采后验收 | 完整磁盘窗口、原始字节/定义、source/observer/writer守恒、TF/时钟/命令关联；缺证 unknown | 用配置声明代替实测或把量测完成改称创新通过 |

调用方未来必须提供的真实对象：

1. 已建立的、独立研究进程中的 RealSenseManager owner（pipeline 已存在、simulate=False、capture_upstream_enabled=True）。本桥不启动/重新打开它，不设置预设或开关。其 5 个方法 read/_read_stage/_raw_frame_diagnostics/_reset_stationary_history/_stationary_history_owner 的磁盘文件 SHA 与 marshal(code) SHA 必须绑定外部 plan；源码必须位于研究根，拒绝正式源码 owner。
2. 实际加载配置、geometry_activation_stamp_ns、runtime_profile 中 unknown/high_accuracy。实际 owner ID 是进程实例/pid/对象/pipeline/SDK 对象的哈希；不是硬件 serial，serial 只接受已读回字段，不伪造。
3. 原 provider 已经计算的一次 gate 快照（source=existing_gate_single_evaluation、相同 owner、value=True、年龄不超过沿用的 0.25 秒）。该快照可在审批后绑定时提供；不得再调用 provider 来填证据或把记录器判断接到控制资格上。
4. 实际发布组件 callbacks 和持续原消息 callbacks。每个声明组件必须包围其真实 API begin/complete/error；API 返回不表示 ROS 传输/订阅者/磁盘成功。异步发布可调用 binding.safe('publication', terminal, snapshot=..., read_id=...)，终态集合见源码。

可执行接入 API 的形状（仅供未来另行授权的独立调用方；此处不生成配置、审批票据或设备实例）：

```python
from research_host import bind_live
host = bind_live(
    existing_independent_owner, actual_loaded_configuration,
    externally_approved_plan, externally_supplied_approval,
    process_instance=actual_process_instance,
    initial_gate=already_computed_original_gate_snapshot,
    publishers=actual_component_callbacks,
)
# 已有观察回调内调用，不创建 ROS Subscriber：
host.observe_context('tf', actual_tf_message)
host.observe_context('tf_static', actual_tf_static_message)
host.observe_context('sdk_command', actual_continuous_command_message)
host.observe_context('accepted_feedback', actual_accepted_feedback_message)
# 选一种 owner 调度方式：start_driver() 接管此独立 owner 的唯一读线程；
# 或在已经明确的唯一 owner 线程使用 read_once / publish_returned。
host.start_driver()
terminal = host.wait(caller_bounded_wait_seconds)
# None 是调用方等待超时，绝不能写成功。还须查看 owner/writer 是否仍在途。
if terminal is not None:
    host.save_control_result()  # 仅控制回执，不是成功封口
```

start_driver 不得与其他直接 owner.read 调用并行。外部线程方式须在同一 owner 线程调用 start 边界读回、read_once，并在最后调用 finish_owner_interval；丢弃/失败发布也须逐项通知。记录器不接管 owner 生命周期；不调用 stop/start/reset/set_option、运动或制动。观察桥失败后 original read 仍按原逻辑返回或抛出原对象，记录只记失败。

边界 advanced.serialize_json 仅在未来已授权的 owner 线程调用；保持原字符串字节和 SHA，区分 preset 已加载字符串、配置 JSON 与实际读回。缺接口/失败时记 unknown；阻塞时 watchdog 限时失败并保留 lease，不假装读回完成。它不查询温度或传感器参数列表。

当前真实分支确实实现；仍缺的是用户授权的真实 owner 实例及当前进程中的发布/上下文实际绑定。没有从现用 CameraNode 获取对象的 IPC 接口，也不能跨进程传递 SDK handle。若只有另一个正式节点里的 owner，本代码不会连接/替换它；须未来另行建立受授权的独立 host 接线。这项现场接入未验证，不能用更多模拟用例替代。

唯一可在本轮执行的公开命令（只读检查，无外部访问）：

```bash
python3 -I -B '{F}/host.py' --check-only --config '{F}/config/live.defaults.json'
```

该命令结构有效时 exit=0，同时明确真实仍 disabled、授权和实际绑定必需。--record/--enable-real 不是偷偷启用的 CLI 选项，会拒绝；真实接收 API 如上，不存在永远 false 的假接收器。
''')
    doc('LIFECYCLE_AND_COUNTS.md','''# 截止、在途、排空及计数

| 时段 | 起点/截止 | 处理与终态 |
|---|---|---|
| 纳入 | bridge 建立时 host monotonic 起算；第 N 个源 read 被纳入，或 T 到达，或观察故障 | 冻结 source cutoff，拒绝新记录纳入；不是机械臂/相机停止命令 |
| 在途收尾 | cutoff + 明确 inflight_sec | 已纳入 read 继续保留 stage、历史可能更新、原异常和返回；timeout=FAILED，不等待 SDK 永远返回 |
| 排空 | 已纳入 read 结束后另计 drain_sec；无在途则从截止起 | 等 owner_interval_done、全部发布终态和已纳入上下文；关闭输入，排空 bounded writer；不能用 Queue.join 无限等待 |
| 采后窗口验收 | writer 已终止且有控制回执后 | 验证字节/SHA/计数及 source/context 联合窗口。只在全窗口 pass 时独立写 RECORDING_INTEGRITY_SEAL，仍不表示科学/实物成功 |

T 不含在途和排空，两者独立登记。尾部 advanced 边界读回在 owner thread 上，受剩余 drain 截止约束；单独 owner_operation 标记避免把阻塞读回锁住 watchdog。源截止与 observation_cutoff、drain_deadline、terminal_monotonic、实际子进程状态分别保存。时间基于调度可用的 host monotonic；0.01 秒 watchdog 检查周期不是系统硬实时或最坏时延证明。

如果 read 在截止前被纳入，即使 N 已满，也必须保存其完整后半段。读错误发生在已进入滤波/可能更新历史之后，PhaseJournal 保存 enter/complete/error 和 trace_complete；不强记“未滤波”。cleanup 异常也保留原语义。observer 出错只失效研究记录，不替换原 read 返回对象或异常对象。

错误优先于正常预算截止：source_budget 后发生 writer/observer/source/publication 故障仍 FAILED。超时会 kill 记录器自己的 writer 子进程，保留部分数据和失败控制回执；不会 kill owner、操作设备、制动或改变运行锁。若 owner read 未返回，保留桥与独占 lease，不能宣布 owner 已停止或强拆 hook。内核不可中断 I/O 或主进程调度暂停不能由 Python 提供绝对停止保证，实际状态必须保留。

writer 子进程只写 PAYLOAD_CLOSED（success_seal=false）；被超时终止后迟到的文件不能自行升级为成功。控制终态缺失/失败、在途未结束、队列损失、写错、发布缺终态、源拒绝、计数不守恒、SHA 改变均拒绝成功验收。子进程 flush + 文件读回 SHA 证明当前读回一致，不宣称掉电耐久性。

| 层 | 明确计数 |
|---|---|
| 源 | 纳入的 read attempts、complete/rejected/errors、filter entered/completed/errors after enter/completion；不等于传感器内部曝光总数 |
| 发布 | read 层 begin/complete/failure/drop/not_due 终态；每组件 begin/complete/error；不等于 transport ack |
| 观察 | received/enqueued/dropped、上下文各流计数、全局观察序号、late_events（关闭区间之外） |
| 写入 | events_written/event_errors/pending/acks、frames_written、payload closure、独立子进程退出状态 |

守恒：source_started=complete+rejected+errors；observer_received=enqueued+dropped；enqueued=events_written+event_errors+pending。采后完整性成功还要求 pending=0、pair/read 身份集合及发布终态集合一致、frame 数一致。事件数量不能当帧数，帧数不能替代每流消息数。源输入早于观察器的丢失/SDK 内部采集量没有计数时保持 unknown。

六平面独立保存：color_native/depth_native/depth_aligned_unfiltered/depth_rectified_unfiltered/rgb/depth_processed。raw 阶段的 SDK 两流身份及 native 像素 SHA 必须与同次 read 的 upstream payload 一致，processed 不能补 native。native 是 SDK 原生交付，不表示传感器固件处理关闭；初始滤波 opaque history 保持 unknown，不追加 reset。

时延：read/各 stage wall 时间包含等待与调度；SDK 帧号不连续只记已观察编号跳变。上下文 arrival、raw header、时钟映射和不确定度分开。writer_arrival_monotonic 这个沿当前实现的字段实际在附件写完、事件追加前采样，应理解为该写入处理检查点；不能当精确入队/磁盘持久化/ROS 曝光时刻。暂无真实 CPU/IO/队列时延数据，不从 synthetic 数字制定生产阈值。

队列条数和编码包字节双界，拒绝超限立即登记损失；这些界不是全进程 RSS 或硬实时保证。默认 128 items/64 MiB queue/24 MiB event 是资源保护上界，本次无真实启用；真实获批界必须明确，消息过大只失败，不能截断后伪造完整帧。
''')
    doc('REMAINING.md','''# 尚未具备的真实运行条件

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
''')
    doc('OFFLINE_RESULTS.md',f'''# 本轮必要离线结果

本轮针对新实现最终执行 8 个文件、62 个唯一应用用例与 5 个 CLI 探针，均通过；全部运行数据为 synthetic_fixture。总耗时 {summary['application_elapsed_sec']:.6f} 秒，详见 checks/DELIVERY_RESULT.json 和每个 worker 原结果。没有重跑旧封存 200 项。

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
''')
    doc('runs/README.md','''# 运行资料（全部离线）

本目录只含新代码的 synthetic_fixture 测试。targeted_r1、full_window_targeted、bridge_final 各自保留原结果、cwd、argv、退出码、耗时、资源预算、stdout/stderr、strace、Python guard 记录、模块路径/源码 SHA、各 session 的原数组/消息/控制回执与 postflight。

完整窗口正向测试实际经过同一有界 writer 进程和采后解码，但输入明确 synthetic，不能用其 RECORDING_INTEGRITY_SEAL 证明真实硬件。故障测试中的 payload/控制失败保留，不能修改成成功。原 bridge_final 汇总因跟踪解析残留为 false，最终核验见 ../checks/kernel_reaudit_v2/result.json；原文件不覆盖。

本目录封口后不追加或重跑。未来再运行需复制到新 followup 并重新固定路径/SHA，真实运行只能在单独授权的新 picture 会话；当前没有真实采集目录或 confirmed 票据。
''')
    doc('logs/COMMANDS.md',f'''# 实际命令与执行记录

以下为本轮实际运行的高层命令；每一个测试/CLI 子进程的精确 argv、cwd、退出码及 strace 完整路径另存 actual_child_commands.json/.txt。代码修改通过 apply_patch 完成，不伪造成执行过的 shell 命令。所有新增源码/文档差异可审查于 diffs/。

```bash
python3 -I -B '{F}/tools/prepare.py'
python3 -I -B '{F}/tools/run_targeted.py' targeted_r1
python3 -I -B '{F}/tools/run_targeted.py' full_window_targeted test_postflight_and_isolation --no-probes
python3 -I -B '{F}/tools/run_targeted.py' bridge_final
python3 -I -B '{F}/tools/recheck_audits.py'
python3 -I -B '{F}/tools/recheck_audits.py' kernel_reaudit_v2
python3 -I -B '{F}/tools/deliver.py' build
```

prepare 核验旧 manifest 1029 项并快照3456旧研究文件/35生产参考文件。高层终端输出有部分在对话工具记录中；本目录不伪造不存在的早期终端全文。应用运行全部独立原始日志在 runs/。本轮还执行了只读 rg/sed/短 Python 汇总检查；一条 removesuffix 检查在Python3.8报错，原测试不受影响。最终 seal 命令及后续只读读回核验记录由 deliver.py seal/verify 产生，见 SEAL_COMMANDS.md 与 SEALED.json。

没有执行 ROS/设备启动、连接、采集、模型、Stage2、抓取评价、安装/下载、训练、生产部署或运行锁修改命令。
''')
    # Callpoint line numbers derive from the actual frozen source, not memory.
    specs=[
        ('realsense_manager.py','def read(', 'OwnerBinding.read / MeasurementBridge.begin_read,end_read','唯一原 read；每次纳入/终态；保留返回及异常'),
        ('realsense_manager.py','def _read_stage(', 'OwnerBinding.install.stage / PhaseJournal.stage','原各 stage enter/complete/error 和错误发生时历史状态'),
        ('realsense_manager.py','def _raw_frame_diagnostics(', 'OwnerBinding.install.raw / MeasurementBridge.raw_frames','SDK帧号/时间域/原生两平面，不再SDK read'),
        ('realsense_manager.py','def _filter_stationary_depth(', 'OwnerBinding.install.gate / encoder_evidence','消费原 provider 单次结果，门限不变'),
        ('realsense_manager.py','def _filter_regional_stationary_depth(', 'OwnerBinding.bind_regional','原 regional._passive_process 阶段与 reset，不新增filter'),
        ('realsense_manager.py','def _reset_stationary_history(', 'OwnerBinding.install.reset / history_reset','原 epoch/reset 事件；记录器不主动重置'),
        ('upstream_capture.py','def descriptor(', 'owner_descriptor.descriptor / MeasurementBridge._complete_pair','原同读payload+原返回；六平面与身份/hash核对'),
        ('camera_node.py','def _passive_notice(', 'ResearchHost.call_publisher,publish_returned / bridge.publication','独立caller的实际publish组件与所有终态；不导入生产CameraNode'),
        ('camera_node.py','def _observe_stationary(', 'ResearchHost.observe_context','原连续命令与accepted完整消息；不调用控制或资格provider'),
        ('camera_node.py','def _setup_passive_context(', 'ResearchHost.observe_context / context_from_tape.derive','未来已有回调传TF/TF_static原bytes/definition；本host不创建订阅'),
    ]
    rows=[];table=[]
    for filename,needle,target,meaning in specs:
        p=F/'sources/callpoints'/filename
        matches=[i for i,line in enumerate(p.read_text().splitlines(),1) if needle in line]
        assert len(matches)==1,(filename,needle,matches)
        n=matches[0];rows.append(dict(reference_path=str(p),line=n,reference_sha256=sha(p),target=target,meaning=meaning))
        table.append(f'| {filename}:{n} `{needle}` | {target} | {meaning} |')
    save(F/'sources/callpoint_mapping.json',dict(rows=rows,scope='frozen candidate reference, never proof of currently running production owner'))
    doc('CALLPOINT_MAP.md','''# 真实调用点与实现差异

以下行号来自 sources/callpoints 的冻结候选副本，不代表当前正在运行的生产进程。精确原路径、旧 SHA、新副本与新 SHA 见 sources/path_mapping.json、final_path_mapping.json、callpoint_mapping.json；来源摘要 retained，不改旧字节。

| 原调用点 | 新独立接口 | 保留的语义 |
|---|---|---|
'''+ '\n'.join(table)+'''

原始配置 canonical JSON/SHA、实际内存 runtime_profile、5个方法磁盘和加载 SHA 分开；高级 JSON 采用 owner 线程上的边界 serialize_json 原字符串及 SHA；原 preset baseline 在内存存在时按原字符串保存。边界读回不冒充逐帧新查询，设备 serial 缺证 unknown。owner/epoch/历史token/资格/reset贯穿 read 与 pair。

相对于旧准备版，本轮增加实际 bind_live/host 与 owner 方法包装、异步进程传输/写入、三个独立截止以及采后从同一磁盘 tape 推导 context 的能力。保留旧 pure validators 和 PhaseJournal。没有修改正式 camera_node、参数/门限/运行锁；没有执行 sources/callpoints 中任何设备/服务入口。

所有 read 阶段自动由原 _read_stage 桥记录；regional 的内部 _passive_process 仍须真实独立 owner 提供（否则明确桥故障，不用模拟绕过）。发布终态包含 publish_complete/failed、not_due、replaced_pending、expired/future/invalid_clock/failure/close/discarded 及 rejected busy/generation 等；每个成功pair必须具组件终态。本完整性首段的drop也记失败，不把选择性发布伪装全源。

TF/上下文规则继续复用旧内容、覆盖、时钟、缺失检查。研究预算null不作为绑定前禁止条件；采后unknown仍不会写完整窗口成功seal。源端SDK帧号、发布API、观察序号与writer_seq各自独立；source_stamp_ns在本host明确为host wall read完成，非ROS/曝光校准时刻。
''')
def seal():
    assert not (F/'SEALED.json').exists()
    p=preserve();assert p['success'];save(F/'checks/preservation_at_seal.json',p)
    assert json.loads((F/'checks/DELIVERY_RESULT.json').read_text())['offline_success']
    doc('logs/SEAL_COMMANDS.md',f'''# 本次封口与只读读回

实际封口入口：`python3 -I -B '{F}/tools/deliver.py' seal`。
此命令重新核对旧资料，写源码 SHA、全部新文件绝对路径和整目录清单，逐项读回后写 SEALED.json。后续只读核验入口：`python3 -I -B '{F}/tools/deliver.py' verify`；stdout为即时读回回执，不向已封口目录追加日志。

SHA256SUMS 不含自身、其 .sha256 和 SEALED.json，避免自引用；SOURCE_SHA256SUMS及其 .sha256 已包含在整目录清单。ALL_NEW_FILES.txt显式包括这三个最终锚点。封口仅是代码/离线交付，不是实时采集成功凭据。
''')
    source=''.join(sha(q)+'  '+str(q.relative_to(F))+'\n' for q in active_files())
    (F/'SOURCE_SHA256SUMS').write_text(source)
    doc('SOURCE_SHA256SUMS.sha256',sha(F/'SOURCE_SHA256SUMS')+'  SOURCE_SHA256SUMS')
    anchors={'SHA256SUMS','SHA256SUMS.sha256','SEALED.json'}
    files={str(q.relative_to(F)) for q in F.rglob('*') if q.is_file()}
    files.update(anchors);files.add('ALL_NEW_FILES.txt')
    doc('ALL_NEW_FILES.txt','\n'.join(str(F/n) for n in sorted(files)))
    paths=sorted(q for q in F.rglob('*') if q.is_file() and str(q.relative_to(F)) not in anchors)
    assert not any(q.is_symlink() for q in F.rglob('*'))
    manifest=''.join(sha(q)+'  '+str(q.relative_to(F))+'\n' for q in paths)
    (F/'SHA256SUMS').write_text(manifest)
    doc('SHA256SUMS.sha256',sha(F/'SHA256SUMS')+'  SHA256SUMS')
    for line in manifest.splitlines():
        h,n=line.split('  ',1);assert sha(F/n)==h,n
    payload=dict(schema='independent_research_code_delivery_seal_v1',sealed_utc=now(),followup=str(F),artifact_manifest_sha256=sha(F/'SHA256SUMS'),
        source_manifest_sha256=sha(F/'SOURCE_SHA256SUMS'),manifest_entries=len(paths),total_files=len(paths)+3,
        verified_readback=True,old_research_files_unchanged=p['old_research_files'],production_reference_files_unchanged=p['production_file_count'],
        application_tests=62,cli_probes=5,audit_parser_cases=7,source_kind='synthetic_fixture_tests_only',real_branch_implemented=True,
        real_enabled=False,real_device_verified=False,confirmed_ticket_generated=False,proposal_60_8_0_60='pending',proposal_30_150='pending',
        model_calls=0,stage2_calls=0,grasp_evaluation_calls=0,artifact_is_not_real_capture_success=True)
    save(F/'SEALED.json',payload)
    print(json.dumps(payload,ensure_ascii=False))
def verify():
    sealed=json.loads((F/'SEALED.json').read_text())
    assert sha(F/'SHA256SUMS')==sealed['artifact_manifest_sha256']
    assert sha(F/'SOURCE_SHA256SUMS')==sealed['source_manifest_sha256']
    for name in ('SOURCE_SHA256SUMS','SHA256SUMS'):
        side=(F/(name+'.sha256')).read_text().split()[0];assert sha(F/name)==side
        for line in (F/name).read_text().splitlines():
            h,n=line.split('  ',1);assert not Path(n).is_absolute() and '..' not in Path(n).parts;assert sha(F/n)==h,n
    actual={str(p) for p in F.rglob('*') if p.is_file()}
    assert actual==set((F/'ALL_NEW_FILES.txt').read_text().splitlines())
    assert len(actual)==sealed['total_files']
    p=preserve();assert p['success']
    print(json.dumps(dict(verified=True,total_files=len(actual),manifest_entries=sealed['manifest_entries'],artifact_manifest_sha256=sealed['artifact_manifest_sha256'],old_research_files_unchanged=p['old_research_files'],production_reference_files_unchanged=p['production_file_count'],writes=0),ensure_ascii=False))
if __name__=='__main__':
    {'build':build,'seal':seal,'verify':verify}[sys.argv[1]]()
