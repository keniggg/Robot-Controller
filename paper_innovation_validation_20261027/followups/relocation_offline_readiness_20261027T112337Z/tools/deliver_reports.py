"""Produce bounded offline delivery reports; no archived entrypoints run."""
import datetime
import difflib
import hashlib
import json
import os
from pathlib import Path
import sys

F=Path(__file__).resolve().parents[1]
R=F.parents[1]
sys.path.insert(0,str(F/'tools'))
sys.excepthook=sys.__excepthook__
from offline_guard import install,audit_state
from syscall_audit import summarize


def sha(raw):return hashlib.sha256(raw).hexdigest()


def put(path,value):
    with path.open('x',encoding='utf-8') as f:json.dump(value,f,ensure_ascii=False,indent=2);f.write('\n')


def main():
    install(F)
    final=F/'runs/acceptance/post_relocation_full_r2'
    result=json.loads((final/'result.json').read_text());preflight=json.loads((final/'preflight.json').read_text())
    if result['status']!='passed' or result['executed_cases']!=200:raise RuntimeError('final necessary regression not passed')
    entry=json.loads((F/'checks/entry_probes_r2.json').read_text())
    if entry['status']!='passed':raise RuntimeError('final entry probes not passed')
    binding={rel:sha((F/rel).read_bytes())==value for rel,value in result['source_sha256_at_test'].items()}
    if not all(binding.values()):raise RuntimeError('tested Python source changed')
    put(F/'checks/final_test_source_binding.json',dict(all_tested_python_files_unchanged=True,files=binding,
        readonly_source_README_updates_not_test_logic=True,audit_reanalysis_note='all kernel network attempts including failures are now counted; original raw traces are reused, not rerun'))
    old=json.loads((F/'checks/history_inventory_before.json').read_text());verified=[]
    for rel,row in old.items():
        p=R/rel;s=p.stat();identity=[s.st_dev,s.st_ino,s.st_size,s.st_mtime_ns,s.st_ctime_ns]
        if sha(p.read_bytes())!=row['sha256'] or identity!=row['identity']:raise RuntimeError('historical source identity changed: '+rel)
        verified.append(rel)
    actual={str(p.relative_to(R)) for p in R.rglob('*') if p.is_file() and p.relative_to(R).parts[0]!='followups'}
    if actual!=set(old):raise RuntimeError('historical namespace file set changed')
    source_archives=[]
    for version,name in [('prep','rgbd_recorder_prep_20261027T030256Z'),('passive','rgbd_passive_wiring_20261027T062204Z')]:
        for prefix,manifest in [('sources','SOURCE_SHA256SUMS'),('run_records','ARTIFACT_SHA256SUMS')]:
            base=R/prefix/name;count=0
            if sha((base/manifest).read_bytes())!=(base/(manifest+'.sha256')).read_text().split('  ',1)[0]:raise RuntimeError('old seal differs')
            for line in (base/manifest).read_text().splitlines():
                value,rel=line.split('  ',1)
                if sha((base/rel).read_bytes())!=value:raise RuntimeError('old manifest mismatch')
                count+=1
            source_archives.append(dict(root=str(base),manifest=manifest,listed_files_verified=count))
    before_policy=json.loads((F/'checks/root_policy_before.json').read_text())
    if sha(Path(before_policy['path']).read_bytes())!=before_policy['sha256']:raise RuntimeError('root policy changed')
    prod=[]
    for row in json.loads((F/'checks/production_before.json').read_text()):
        value=sha(Path(row['path']).read_bytes());prod.append(dict(path=row['path'],sha256=value,unchanged=value==row['sha256']))
    if not all(p['unchanged'] for p in prod):raise RuntimeError('finite production sources changed')
    put(F/'checks/final_preservation.json',dict(historical_files_sha_and_identity_verified=len(verified),historical_file_set_unchanged=True,
        old_seals_verified=source_archives,old_sources_bytecode_or_cache_added=False,root_AGENTS_unchanged=True,
        production_files=prod,limited_production_scope=True,old_D_F_WSL_material_not_modified=True))
    reviewed=[];workers=[]
    for row in result['worker_commands']:
        checked=summarize(row['syscall_log'],row['cwd'],F)
        if checked['actual_network_syscalls'] or checked['outside_persistent_writes'] or checked['unresolved_relevant_lines'] or checked['pending_unfinished_lines']:
            raise RuntimeError('stricter final syscall recheck did not pass: '+row['test_file'])
        if any(Path(x['executable']).resolve()!=Path(sys.executable).resolve() for x in checked['actual_execs']):raise RuntimeError('unexpected actual external executable')
        reviewed.append(dict(variant=row['variant'],test_file=row['test_file'],**checked))
        workers.append(json.loads((Path(row['output'])/'result.json').read_text()))
    for row in entry['cases']:
        trace=F/'logs'/('entry_probes_r2__'+row['case_id'].split('::')[1]+'.syscalls.log')
        checked=summarize(trace,row['cwd'],F)
        if checked['actual_network_syscalls'] or checked['outside_persistent_writes'] or checked['unresolved_relevant_lines']:raise RuntimeError('entry recheck failed')
    put(F/'checks/final_syscall_audit_rechecked.json',dict(status='passed',worker_runs=reviewed,entry_probes_passed=3,
        final_kernel_network_attempts=0,final_outside_persistent_writes=0,failed_network_attempts_also_counted=True))
    roots={};all_reads=set();all_writes=set();all_modules={}
    for row in reviewed:
        all_reads.update(p for p in row['read_open_paths'] if p)
        all_writes.update(p for p in row['write_paths'] if p);all_writes.update(p for p in row['mutation_paths'] if p)
    for worker in workers:all_modules.update(worker['module_origins'])
    vendor=[]
    for version in ('prep','passive'):
        data=json.loads((F/'src'/version/'path_mapping.json').read_text())
        for row in data['entries']:
            if not row['id'] in ('collector_legacy','upstream_depth','geometry_bitmap'):continue
            p=F/'src'/version/row['relative_copy']
            vendor.append(dict(variant=version,id=row['id'],historical_identity=row['historical_copied_path'],actual_current_path=str(p),
                original_sha256=row['sha256'],current_sha256=sha(p.read_bytes()),seen_in_actual_read_trace=str(p) in all_reads))
    if not all(v['seen_in_actual_read_trace'] and v['current_sha256']==v['original_sha256'] for v in vendor):raise RuntimeError('vendor origins not verified')
    put(F/'checks/verified_vendor_origins.json',vendor)
    put(F/'checks/actual_path_summary.json',dict(actual_read_open_paths=sorted(all_reads),actual_successful_write_or_mutation_paths=sorted(all_writes),
        module_origins=all_modules,working_directories=sorted({r['cwd'] for r in result['worker_commands']}),
        cache_environment_examples=[w['cache_environment'] for w in workers[:2]],
        final_source_bytecode_directories=[str(p) for p in (F/'src').rglob('__pycache__')],
        scope='project workers including native library file opens/mutations from strace, Python audit details per worker, and master audit; no claim about unrelated running processes'))
    cpu=sum(w['process_cpu_sec'] for w in workers);rss=max(w['maximum_rss_kib'] for w in workers)
    put(F/'checks/final_metrics.json',dict(cases=200,prep_cases=73,passive_cases=127,test_files=27,workers=result['actual_workers'],
        wall_sec=result['measured_wall_sec'],worker_cpu_sum_sec=cpu,max_single_worker_rss_kib=rss,
        full_repository_regression=False,physical_task_measurement=False,entry_probes=3))
    # A reviewable policy patch is delivered instead of violating the user's followup-only write boundary.
    policy=Path(before_policy['path']).read_text()
    addition='''
## 研究资料目录与正式抓取程序隔离（待按授权应用）

- 正式机械臂抓取程序不得读取或使用项目下的 `交接指令/`、`新实验记录/`、`补充资料/` 和 `paper_innovation_validation_20261027/` 中的代码、配置、标定、模型、数据、方法或交接实施步骤。
- 正式抓取保持原有补充视角流程。用户明确指定的独立研究、文件迁移和只读文件核验允许执行，不能将此例外当作生产接入许可。
'''
    (F/'diffs/root_policy_addition.proposed.patch').write_text(''.join(difflib.unified_diff(policy.splitlines(True),(policy+addition).splitlines(True),fromfile='a/AGENTS.md',tofile='b/AGENTS.md')))
    (F/'PATH_MAP.md').write_text(f'''# 当前来源与读写映射

| 对象 | 原封存/历史身份 | 本轮实际位置与权限 |
|---|---|---|
| 准备版 | {R}/sources/rgbd_recorder_prep_20261027T030256Z | {F}/src/prep，只读执行副本 |
| 接线版 | {R}/sources/rgbd_passive_wiring_20261027T062204Z | {F}/src/passive，只读执行副本 |
| 三份 vendor | context.source_provenance 的完整旧 copied_path 与原 SHA | 各副本 path_mapping.json 的唯一 ID + relative_copy；三份 SHA 均不变，无 basename 猜测或旧路径 fallback |
| 代码布局 | context 旧 code_dir/run_dir 留在 historical/context.json | layout.json 明确相对位置，research_paths 限定本轮绝对写域；实际 __file__ 与 cwd 分离 |
| 新运行输出 | 旧 SanStand run_dir 仅历史来源 | {F}/runs/prep 与 {F}/runs/passive |
| 主控日志/系统调用 | 不追加旧日志 | {F}/runs/acceptance/下各新轮次及 {F}/logs |
| 临时/缓存 | 不使用旧源码或默认 /tmp 写入 | 各 worker 输出下 tmp/cache/mplconfig；-I -B 禁止字节码写入 |
| 真实默认配置 | enabled=false | 新 adapter_root；disabled_control/disabled_output 均在本轮 runs/passive，未生成真实票据 |
| 开启分支 | 本轮无真实授权 | 仅 synthetic_fixture + simulation_only=true + external_access_allowed=false + 离线守卫生效 |
| 历史封包/采集/迁移/生成入口 | 原文件只读保留 | 新副本对应 main 禁用，不运行旧 FUTURE/NEXT |

完整文件旧 SHA→新 SHA 在 diffs/source_sha_matrix.json；精确映射在 checks/copy_mappings.json、各版 path_mapping.json 与 checks/verified_vendor_origins.json。actual_path_summary.json 和每个 worker 的 actual_python_io.json / syscall 日志列出实际位置。未来整体换根仍须显式重新授权/适配边界，不能把任意根当成写域。
''',encoding='utf-8')
    (F/'runs/README.md').write_text(f'''# 本轮迁移后离线验收

| 阶段 | 软件证据 | 含义 |
|---|---|---|
| 迁移前 | 原准备版 53 项、原接线版 full_r4 102 项（53+49） | 保留的历史软件记录，未重跑封存入口；原源码包 SHA 51b15911a5c405a314831281c756c9a892ccec0949845c76961713322cbbc729。原 exporter 有 1 项测试后工具变化，不冒称全包与历史测试全绑定。 |
| 本次迁移后 | 准备副本 73=53+20；接线副本 127=102+20+5；共 200 个版本/用例组合，27 文件，无缺漏/重复/skip | post_relocation_full_r2，全新副本路径/输出契约改变后必要回归；跨版本重复的 53 项不是新增独立科学证据。另有 3 个命令入口探针通过。 |
| 真实设备 | 尚未验证 | 无 ROS/SDK/机械臂连接、参数查询或采集，模拟不能当真实现场证据。 |

最终回归 {result['actual_workers']} worker，wall {result['measured_wall_sec']:.6f} 秒，worker CPU 合计 {cpu:.6f} 秒，单 worker RSS 最大 {rss} KiB；不是全任务同时峰值或在线开销。预检 I/O some avg10=14.59，按预算由最多8降到2；12个可用CPU、内存约9.1 GiB。前一代码轮次 full_r1 曾8 worker约13.1秒通过，之后入口异常钩子发现实质边界问题才重验，不是无故重复。无算法提速结论。

路径验收覆盖当前副本加载、不同 cwd、独立根不误引另一份副本、错误 SHA、缺失/重复/歧义映射、路径穿越/软链接拒绝、输出越界、旧目录写入拒绝、默认关闭、显式模拟开启及外部访问拒绝。原53项的同帧身份、六平面、几何/单位、队列与计数兼容语义通过。source/publication/observer/writer 分层保持；stage v2 与 v1 兼容接口不混写。

最终所有200项的 Python源码 SHA 与执行时一致；最终原始 strace 重新按“包括失败的全部网络内核调用”审计，网络尝试0、域外持久写入0、相关未解析行0。新src无 __pycache__。所有 vendor实际读取位置在本副本，SHA等于保留原值。Python审计同时保留被拒绝的 socket/未批准子进程和旧路径写入尝试；它们在内核调用/文件创建前被拒绝。

失败历史不隐藏：adaptation_r1 因历史生成器字符串内也含 def main 而拒绝模糊文本替换，改用 AST；targeted_paths_r1 的测试软链接删除被守卫误判，修复为只对 unlink/rename 解析父目录且 open/write 仍跟随目标校验；入口探针 r1 的未处理异常触发 Ubuntu apport，发生 ::1 的 socket/bind 临时端口探测（无 connect），原 trace 保留。后者通过受控拒绝、禁用扩展异常钩子、守卫提前及最终3探针/200项重验修正。不能把整轮所有历史网络内核调用说成0；新增模型/完整网络推理、Stage2、抓取评价始终0。

最终结果：[result](acceptance/post_relocation_full_r2/result.json)；[资源](acceptance/post_relocation_full_r2/preflight.json)；[命令与 cwd](acceptance/post_relocation_full_r2/result.json)；更严格复核见外层 checks/final_syscall_audit_rechecked.json；完整失败/修正记录见外层 failures/、checks/entry_probes.json 与各旧轮次。
''',encoding='utf-8')
    (F/'IO_AUDIT.md').write_text(f'''# 实际加载与 I/O 审核

最终回归从本轮根、各版代码根、neutral_cwd 等4个实际 cwd 启动独立子进程；另外两个套件入口从 `/home/zhuyupei/alicia_wa_full` 执行 --describe。-I 关闭当前目录/PYTHONPATH 隐式导入，代码入口按 __file__ 和显式映射定位，不从旧位置补读。

| 路径类别 | 实际检查 | 结果 |
|---|---|---|
| 模块与 vendor | module_origins、vendor __file__用例、原SHA、实际open trace | 全在本轮src；三份vendor保留SHA，无旧工具目录 fallback |
| 子进程 | 仅允许 strace 包裹当前显式 worker；argv/cwd/环境逐项存档 | 最终实际exec仅Python；未批准 true/uname 探针在执行前拒绝 |
| 默认配置 | 新默认adapter/output/control路径，enabled=false | 真实入口关闭；模拟开启需显式标记和guard |
| 日志/运行结果 | 主控与各worker文件路径、native open/write/unlink/rename日志 | 仅本轮followup域，未追加旧日志 |
| 临时/缓存 | TMPDIR、TMP、TEMP、XDG_CACHE_HOME、MPLCONFIGDIR、NUMBA_CACHE_DIR、PYTHONPYCACHEPREFIX | 指向worker域，禁用字节码；旧目录未新增文件 |
| 系统依赖 | /usr、/etc 等已安装Python/NumPy/OpenCV库和配置读取 | 只读依赖；没有安装/下载，系统pyc读取不等于旧研究目录生成pyc |
| 初始/最终审查工具 | 显式代码审查与本轮写域审计 | 来源旧档只读，新增脚本/清单/报告均在本轮 |
| 禁用资料目录 | 正式35个有限源/配置文件字面量扫描 | 没有发现引用；未启动正式程序，不声称证明全部动态依赖或当前加载版本 |

详表：checks/static_io_calls.json（662处AST I/O调用）、checks/path_literals.json（56处路径字面量，含未执行历史代码）、checks/actual_path_summary.json、每个worker actual_python_io.json、launch_logs/*.syscalls.log。静态字面量不冒充实际访问。Python守卫与native trace互相补充；审计范围是本轮进程，不是同机所有进程或操作系统权限隔离。
''',encoding='utf-8')
    (F/'REMAINING.md').write_text('''# 剩余阻断项

- 在本轮明示布局/依赖/守卫下，独立研究副本的离线装载、输出与回归阻断已解决。后续再整体迁移要显式重建边界/映射并复验，不能回退旧路径。
- 真实SDK/ROS/设备入口有意关闭；实际owner、配置/高级JSON读回、真实帧率和额外开销、反馈/TF时效仍未验证。当前不能安全/获准直接用本副本真实采集或正式接入。
- TF链、全窗口覆盖、时钟和消息时效契约见 TF_AND_CONTEXT_GAPS.md；capture_accepted只代表软件记录技术条件。未擅自添加阈值。
- opaque初始历史未知，边界JSON不是逐帧读回，可能更新不是泄漏证明。缺状态/序列不做精确回放；旧数据不改标新预设。
- N/T、warmup/analysis和30+150未确认；深度/配准独立误差、TCP、夹爪净距/回差及H1/H2/等预算收益等科学证据仍缺，见下一阶段研究方案。
- 三资料目录禁止正式抓取程序读取/使用的规则已在本轮AGENTS和PRODUCTION_EXCLUSION.md交付。为遵守“所有新增写入只在本轮followups”，现有根AGENTS与生产程序不改；根文档追加补丁仅在diffs中提供、未应用。这不是已部署的运行时访问黑名单。正式流程仍使用原有补充视角方法。
- 生产证据仅限35个源/配置文件SHA与字面量扫描，不推断当前运行进程已加载某版本，不为补足证据连接ROS或设备。
''',encoding='utf-8')
    command_rows=[
        dict(argv=['/usr/bin/python3','-I','-B','tools/prepare_copies.py'],phase='prepare',result='checks/static_initial.json'),
        dict(argv=['/usr/bin/python3','-I','-B','tools/adapt_copies.py'],phase='adaptation_r1_failed',result='failures/adaptation_r1/result.json'),
        dict(argv=['/usr/bin/python3','-I','-B','tools/adapt_copies.py'],phase='adaptation_r2_passed',result='checks/adaptation_scope.json'),
        dict(argv=['/usr/bin/python3','-I','-B','tools/inspect_paths.py'],phase='static_review',result='checks/static_io_calls.json')]
    put(F/'logs/preparation_commands_recorded.json',dict(cwd=str(F),commands=command_rows,recorded_after_execution=True,
        note='full regression/entry argv, cwd and child environments are in logs/commands.jsonl and result.json records; no historical entrypoints were invoked'))
    history=[]
    for p in sorted((F/'runs/acceptance').glob('*/result.json')):
        d=json.loads(p.read_text());history.append(dict(path=str(p),status=d['status'],cases=d['executed_cases'],final=p==final/'result.json'))
    put(F/'checks/validation_history.json',dict(regression_runs=history,failed_adaptation='failures/adaptation_r1',failed_guard_cleanup='failures/targeted_paths_r1',
        failed_entry_probe='checks/entry_probes.json',final_entry_probe='checks/entry_probes_r2.json',final_source_binding='checks/final_test_source_binding.json'))
    receipt=dict(status='complete_isolated_path_adaptation_and_post_relocation_offline_acceptance',followup_root=str(F),
        history=dict(software_passes_before_relocation={'prep':53,'passive':102},historical_files_unchanged=len(verified),
            historical_passive_tar_sha256='51b15911a5c405a314831281c756c9a892ccec0949845c76961713322cbbc729',old_export_tool_post_test_change_retained=True),
        current_offline=dict(prep_variant_case_pairs=73,passive_variant_case_pairs=127,total_variant_case_pairs=200,entry_probes=3,
            test_files=27,workers=result['actual_workers'],wall_sec=result['measured_wall_sec'],missing=0,duplicates=0,skipped=0,
            all_tested_python_source_sha_bound=True,final_network_kernel_attempts=0,final_outside_persistent_writes=0),
        historical_failed_entry_probe=dict(socket_calls=1,loopback_bind_calls=1,connect_calls=0,trace_preserved=True,fixed_and_reverified=True),
        production=dict(limited_files_sha_unchanged=35,source_or_config_or_lock_changes=0,root_policy_modified=False,root_policy_patch_only=True),
        real_device_validation='not_performed',real_configuration_enabled=False,budget_30_150='pending',
        actions=dict(ROS_started_or_connected=0,camera_or_arm_started_or_connected=0,actual_device_parameter_queries=0,
            deployments=0,captures=0,new_model_or_complete_network_inference_calls=0,Stage2_calls=0,grasp_evaluation_calls=0,training=0,install=0,download=0,old_cleanup=0),
        next_stage='plan_only_separate_isolated_research_authorization_required',finished_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),stop_after_delivery=True)
    put(F/'FINAL_RECEIPT.json',receipt)
    (F/'README.md').write_text('''# 独立研究副本路径适配与迁移后离线交付

本轮仅在当前 followups 目录新增文件，原封存资料、三个研究资料目录、正式源码/配置/运行锁与现有根说明均未改。

| 验收阶段 | 结论 |
|---|---|
| 迁移前软件记录 | 准备版53、接线版102，保持历史身份及旧SHA |
| 本次迁移后离线 | 准备副本73、接线副本127，共200个版本/用例组合；3个入口探针通过 |
| 真实设备 | 尚未验证；真实配置关闭，无部署/采集 |

- [最终回执](FINAL_RECEIPT.json) / [运行README与失败修正历史](runs/README.md)
- [来源/输出路径映射](PATH_MAP.md) / [完整源码差异](diffs/source_changes.patch) / [旧新SHA矩阵](diffs/source_sha_matrix.json)
- [准备副本源码说明](src/prep/README.md) / [接线副本源码说明](src/passive/README.md)
- [实际读写审查](IO_AUDIT.md) / [TF与时效验收缺项](TF_AND_CONTEXT_GAPS.md) / [剩余阻断](REMAINING.md)
- [正式抓取资料隔离规则](PRODUCTION_EXCLUSION.md) / [下一阶段方案，未执行](NEXT_ISOLATED_RESEARCH_PLAN.md)
- [实际命令日志](logs/commands.jsonl) / [全部新增文件完整地址](ALL_NEW_FILES.absolute.txt)
- [源码SHA](sources/NEW_SOURCE_SHA256SUMS) / [全部交付SHA](SHA256SUMS) / [封口](SEALED.json)

正式抓取程序不得读取或使用交接指令、新实验记录、补充资料及本研究目录。当前明确指定的研究阅读/迁移允许执行；正式抓取继续原有补充视角流程。根策略补丁仅交付未应用，遵守本轮写域边界。

完整历史包含一次未处理异常触发apport本机IPv6探测（socket/bind，无connect）的失败入口；已修正并重验，未删除或改称通过。最终验收没有网络内核调用，模型/完整网络推理、Stage2、抓取评价调用全轮为0。完成后停止，不自动真实采集或GPU研究。
''',encoding='utf-8')
    with (F/'logs/commands.jsonl').open('a',encoding='utf-8') as f:f.write(json.dumps(dict(argv=[sys.executable,'-I','-B',str(Path(__file__).resolve())],cwd=os.getcwd(),result=str(F/'FINAL_RECEIPT.json')),ensure_ascii=False)+'\n')
    (F/'checks/report_generation_python_io.json').write_text(json.dumps(audit_state(),ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(dict(status=receipt['status'],old_files_unchanged=len(verified),current_case_pairs=200,entry_probes=3,followup=str(F)),ensure_ascii=False))


if __name__=='__main__':main()
