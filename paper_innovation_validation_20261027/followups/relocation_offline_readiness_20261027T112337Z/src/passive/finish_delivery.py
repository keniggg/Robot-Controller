"""Seal this isolated offline delivery. No ROS/device imports or deployment."""
import ast
import datetime
import difflib
import gzip
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tarfile

HERE=Path(__file__).resolve().parent
CTX=json.loads((HERE/'context.json').read_text())
RUN=Path(CTX['run_dir'])
OLD_CODE=Path(CTX['baseline_code_dir']);OLD_RUN=Path(CTX['baseline_run_dir'])


def sha(raw):return hashlib.sha256(raw).hexdigest()


def json_write(path,value):
    with path.open('x',encoding='utf-8') as f:json.dump(value,f,ensure_ascii=False,indent=2);f.write('\n')


def write(path,text):
    with path.open('x',encoding='utf-8') as f:f.write(text)


def command(label,argv,cwd):
    result=subprocess.run(argv,cwd=str(cwd),stdin=subprocess.DEVNULL,stdout=subprocess.PIPE,stderr=subprocess.PIPE,check=False)
    (RUN/'logs'/(label+'.stdout.log')).write_bytes(result.stdout)
    (RUN/'logs'/(label+'.stderr.log')).write_bytes(result.stderr)
    with (RUN/'logs/commands.jsonl').open('a',encoding='utf-8') as f:
        f.write(json.dumps(dict(label=label,argv=argv,cwd=str(cwd),returncode=result.returncode),ensure_ascii=False)+'\n')
    if result.returncode:raise RuntimeError(label+' failed; existing results preserved')
    return result.stdout.decode('utf-8','replace').strip()


def location(path,name):
    nodes=ast.walk(ast.parse(path.read_text()))
    return next(n.lineno for n in nodes if isinstance(n,(ast.FunctionDef,ast.ClassDef)) and n.name==name)


def manifest(root,path,exclude):
    files=sorted(p for p in root.rglob('*') if p.is_file() and str(p.relative_to(root)) not in exclude)
    if any(p.is_symlink() for p in files):raise RuntimeError('unexpected symlink in delivery')
    write(path,''.join(sha(p.read_bytes())+'  '+str(p.relative_to(root))+'\n' for p in files))
    return files


def verify_manifest(root,path):
    count=0
    for line in path.read_text().splitlines():
        value,rel=line.split('  ',1)
        if sha((root/rel).read_bytes())!=value:raise RuntimeError('SHA mismatch: '+rel)
        count+=1
    return count


def main():
    raise RuntimeError('historical entrypoint disabled; use guarded post-relocation regression only')
    if not os.path.ismount('/media/zhuyupei/SanStand'):raise RuntimeError('SanStand absent; no fallback')
    if (RUN/'SEALED.json').exists() or (HERE/'SOURCE_SHA256SUMS').exists():raise RuntimeError('already sealed; never overwrite')
    full=json.loads((RUN/'workers/full_r4/result.json').read_text())
    if full['status']!='passed' or full['executed_cases']!=102:raise RuntimeError('final suite not accepted')
    tested={rel:sha((HERE/rel).read_bytes())==value for rel,value in full['code_sha256'].items()}
    changed_tested=[rel for rel,unchanged in tested.items() if not unchanged]
    if set(changed_tested)-{'export_passive_examples.py'}:raise RuntimeError('tested runtime/test source changed after acceptance')
    json_write(RUN/'checks/validation_binding.json',dict(final_suite='workers/full_r4',tested_files=len(tested),
        all_tested_runtime_and_test_source_bytes_unchanged=True,files=tested,
        changed_delivery_tooling_after_suite=changed_tested,
        tooling_change_reason='offline exporter wait increased with bounded stack diagnostics after an unsealed 10s attempt; runtime/test modules unchanged',
        later_added_delivery_tooling=['finish_delivery.py'],later_added_docs=['README.md','CONTRACT.md','FUTURE_FIXED_VIEW.md']))
    for label,cwd,filename in [
        ('final_old_source_seal',OLD_CODE,'SOURCE_SHA256SUMS.sha256'),
        ('final_old_source_files',OLD_CODE,'SOURCE_SHA256SUMS'),
        ('final_old_run_seal',OLD_RUN,'ARTIFACT_SHA256SUMS.sha256'),
        ('final_old_run_files',OLD_RUN,'ARTIFACT_SHA256SUMS')]:
        command(label,['sha256sum','--check','--strict',filename],cwd)
    old_source_count=verify_manifest(HERE/'baseline',HERE/'baseline/SOURCE_SHA256SUMS')
    provenance=[]
    for rel in ['README.md','PREPARATION_REPORT.md','FINAL_RECEIPT.json','checks/validation_history.json','results/existing_r2/result.json']:
        p=OLD_RUN/rel
        if p.is_file():
            raw=p.read_bytes();name='sealed_prep_'+rel.replace('/','__')
            (RUN/'sources'/name).write_bytes(raw)
            provenance.append(dict(original_path=str(p),copied_path=str(RUN/'sources'/name),bytes=len(raw),sha256=sha(raw)))
    json_write(RUN/'sources/sealed_prep_runtime_manifest.json',provenance)
    original=json.loads((HERE/'production_source_manifest.json').read_text())
    matrix=[];production_ok=True
    for row in original:
        p=Path(row['original_path']);st=p.stat();raw=p.read_bytes()
        identity=[st.st_dev,st.st_ino,st.st_size,st.st_mtime_ns,st.st_ctime_ns]
        exact=(sha(raw)==row['sha256'] and identity==row['source_identity'])
        production_ok &= exact
        baseline=HERE/'production_baseline'/row['relative_path'];candidate=HERE/'candidate_ws'/row['relative_path']
        if sha(baseline.read_bytes())!=row['sha256']:raise RuntimeError('frozen baseline mismatch')
        matrix.append(dict(relative_path=row['relative_path'],original_path=str(p),original_sha256=row['sha256'],
            candidate_sha256=sha(candidate.read_bytes()),changed_candidate=sha(candidate.read_bytes())!=row['sha256'],
            original_identity_and_sha_unchanged=exact))
    if not production_ok:raise RuntimeError('production source changed; do not replace or declare unchanged')
    pkg='src/alicia_flexible_grasp_supervisor/'
    vision=pkg+'src/alicia_flexible_grasp/vision/'
    for name in ('passive_owner.py','passive_bootstrap.py'):
        rel=vision+name;p=HERE/'candidate_ws'/rel
        matrix.append(dict(relative_path=rel,original_path=None,original_sha256=None,candidate_sha256=sha(p.read_bytes()),changed_candidate=True,new_candidate_only=True))
    json_write(RUN/'diffs/source_sha_matrix.json',matrix)
    changed=[r for r in matrix if r['changed_candidate']]
    if len(changed)!=6:raise RuntimeError('unexpected production scope')
    patch=[]
    for row in changed:
        rel=row['relative_path'];a=HERE/'production_baseline'/rel;b=HERE/'candidate_ws'/rel
        patch+=difflib.unified_diff(a.read_text().splitlines(True) if a.exists() else [],b.read_text().splitlines(True),
            fromfile='a/'+rel if a.exists() else '/dev/null',tofile='b/'+rel)
    write(RUN/'diffs/production_callpoints.patch',''.join(patch))
    patch=[]
    excluded={'baseline','candidate_ws','production_baseline'}
    current={str(p.relative_to(HERE)):p for p in HERE.rglob('*') if p.is_file() and p.relative_to(HERE).parts[0] not in excluded}
    prior={str(p.relative_to(HERE/'baseline')):p for p in (HERE/'baseline').rglob('*') if p.is_file()}
    for rel in sorted(set(current)|set(prior)):
        if rel in ('SOURCE_SHA256SUMS','SOURCE_SHA256SUMS.sha256'):continue
        a=prior.get(rel);b=current.get(rel)
        try:old=a.read_text() if a else '';new=b.read_text() if b else ''
        except UnicodeError:continue
        if old!=new:patch+=difflib.unified_diff(old.splitlines(True),new.splitlines(True),fromfile='prep_v1/'+rel,tofile='passive_v2/'+rel)
    write(RUN/'diffs/adapter_vs_sealed_prep.patch',''.join(patch))
    wt=Path(original[0]['original_path']).parents
    deployment=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
    head=command('production_git_head',['git','--no-optional-locks','rev-parse','HEAD'],deployment)
    branch=command('production_git_branch',['git','--no-optional-locks','branch','--show-current'],deployment)
    preservation=dict(old_source_manifest_verified=True,old_run_manifest_verified=True,baseline_copy_verified_files=old_source_count,
        old_source_manifest_sha256=sha((OLD_CODE/'SOURCE_SHA256SUMS').read_bytes()),
        old_run_manifest_sha256=sha((OLD_RUN/'ARTIFACT_SHA256SUMS').read_bytes()),
        production_files_verified=len(original),original_production_identity_and_sha_unchanged=production_ok,
        candidate_changed_existing_files=4,candidate_new_files=2,production_git_head=head,production_git_branch=branch,
        camera_yaml_unchanged=True,depth_preset_unchanged=True,old_results_modified=0,deployed_files=0)
    json_write(RUN/'checks/final_preservation.json',preservation)
    points=[
        (pkg+'scripts/camera_node.py','__init__','显式启用时才构造 observer；关闭不额外订阅/读回'),
        (pkg+'scripts/camera_node.py','_make_camera','绑定真实 manager 工厂；不调用 start 来验收'),
        (pkg+'scripts/camera_node.py','spin','read 前 poll，返回后完整源快照，发布前 source event，独立 read_id'),
        (pkg+'scripts/camera_node.py','publish_image','RGB/处理后深度的 publish API begin/complete/error'),
        (pkg+'scripts/camera_node.py','_observe_stationary','原 gate 回调只执行一次，finally 记录原消息'),
        (pkg+'scripts/camera_node.py','_setup_passive_context','opt-in TF/TF_static；原回调缺失时才加 command/feedback 订阅'),
        (vision+'passive_owner.py','read','原 read 的完整阶段与实际最终异常；借用同一 owner'),
        (vision+'passive_owner.py','_raw_frame_diagnostics','原 SDK 帧号/时间域及 native 输入；拒绝也有证据'),
        (vision+'passive_owner.py','_reset_stationary_history','实际 epoch 前后及原因；不主动重置'),
        (vision+'realsense_manager.py','_filter_stationary_depth','只观察既有 encoder_active；不重算/放宽资格'),
        (vision+'regional_stationary_depth.py','_passive_process','准确区域 SDK process 进入、完成、异常点'),
        (vision+'latest_rgbd_publication.py','submit','read_id 不依赖 raw upstream payload，保留原 admission 阈值'),
        (vision+'latest_rgbd_publication.py','_passive_notice','发布 worker drop/failure/terminal 与源错误分开')]
    table=['# 生产调用点差异\n\n候选修改 4 个旧文件，新增 2 个辅助文件；实际在用分支逐文件身份与 SHA 保持。\n\n| 候选路径:行 | 点位 | 行为 |\n|---|---|---|\n']
    callpoints=[]
    for rel,name,reason in points:
        line=location(HERE/'candidate_ws'/rel,name);callpoints.append(dict(relative_path=rel,line=line,name=name,behavior=reason))
        table.append('| `%s:%d` | `%s` | %s |\n'%(rel,line,name,reason))
    table.append('\n完整差异见 [patch](diffs/production_callpoints.patch)，原 SHA/候选 SHA 见 [矩阵](diffs/source_sha_matrix.json)，与已封口准备版的差异见 [旧版对照](diffs/adapter_vs_sealed_prep.patch)。`camera.yaml`、`depth_preset.py`、carton/saved_baseline 备选未修改。\n')
    write(RUN/'CALLPOINT_DIFF.md',''.join(table));json_write(RUN/'checks/callpoints.json',callpoints)
    workers=[json.loads((Path(r['output'])/'result.json').read_text()) for r in full['worker_runs']]
    metrics=dict(final_suite='workers/full_r4',files=full['test_files'],cases=full['executed_cases'],workers=full['actual_workers'],
        wall_sec=full['measured_wall_sec'],worker_process_cpu_sum_sec=sum(r['process_cpu_sec'] for r in workers),
        max_single_worker_rss_kib=max(r['maximum_rss_kib'] for r in workers),
        skipped=sum(len(r['skipped']) for r in workers),missing=full['missing_cases'],duplicates=full['duplicate_case_count'],
        prohibited_modules_loaded=[n for r in workers for n in r['prohibited_modules_loaded']],
        guard_blocked_actions=[a for r in workers for a in r['guard_blocked_actions']],
        online_latency_measured=False,hardware_performance_measured=False,complete_repository_regression=False)
    json_write(RUN/'checks/offline_acceptance_metrics.json',metrics)
    examples=json.loads((RUN/'results/simulated_phase_examples_r3/result.json').read_text())
    if len(examples['rows'])!=5 or examples['prohibited_modules_loaded']:raise RuntimeError('example validation missing')
    write(RUN/'OFFLINE_ACCEPTANCE.md',f'''# 离线验收

最终完整适配器套件 [full_r4](workers/full_r4/result.json)：{full['test_files']} 文件、{full['executed_cases']} 用例、{full['actual_workers']} 个隔离 worker 全通过，无 skip、遗漏、重复或硬件/模型模块导入。耗时 {full['measured_wall_sec']:.6f} 秒；worker 进程 CPU 累计 {metrics['worker_process_cpu_sum_sec']:.6f} 秒；单 worker 峰值 RSS 最大 {metrics['max_single_worker_rss_kib']} KiB（不是全任务同时驻留峰值）。源码绑定见 [清单](checks/validation_binding.json)。

开始前 [资源](workers/full_r4/preflight.json) 实测 CPU affinity/配额、内存、负载、I/O 压力及既有进程，预留 4 个可用 CPU，受控选取 8 worker、nice10、BLAS/OMP=1。已有相机/机械臂进程只由 /proc 被动识别；未连接或改变。预检不能冒充在线负载或反馈时延测试。

测试覆盖：原 read AST 保持；默认关闭工厂；相同模拟输入下原路径/观察路径像素与 gate 次数一致；SDK 原始行、私有 owner/epoch、开始/结束 JSON 原字节；逐帧引用不冒充新读回；read 拒绝/异常与发布失败分开；区域独立滤波器/原零像素拒绝门限；SDK process 部分更新及清理异常；真实候选 spin/publish_image 调用点的 AST 类体隔离执行；TF/连续命令原消息序列化与 gate 回调一次；有限队列/字节边界；后台写失败；四层计数、六平面 SHA/封口；pending/模拟/过时请求拒绝；预算截止后不把生产正常 read 纳入本次窗口。

[5 份持久模拟现场](results/simulated_phase_examples_r3/result.json) 包含正常输入、wait 失败、滤波部分更新失败、清理替换异常、区域滤波部分更新失败。每份有 source_tape、原生数组（若 SDK 模拟输入已经取得）、phase_result、writer 结果和读回验证。source_kind 全为 synthetic_fixture；这些不是新实采，也不证明旧现场泄漏。导出 r2 在 10 秒等待后未封口，原文件和失败回执保留；仅离线 exporter 改为带栈诊断的最长 90 秒等待，运行/测试模块未变，未把该轮记为完成。

旧 sealed 准备版的 53 用例及 9 帧旧资料验收是历史证据，本轮只验证其原 manifest 并保留报告，没有重新采集或把旧帧改标新预设。最终 102 项包含保留的 53 项兼容测试和新增的 49 项被动接线用例。[验证历史](checks/validation_history.json) 保留每轮来源；后续运行只因阶段语义、计数/失败收口、纳入截止发生实际代码变化而进行。

隔离守卫拒绝 ROS/SDK/模型导入、socket、子进程和外盘 worker 域外写入；日志中有 Python3.8 uuid/platform 的可选 uname 探针被拒绝，及专用拒绝测试，不是已执行外部动作。完整网络、Stage2、抓取评价调用均为 0。未进行整个机器人仓库回归、真实消息传输、SDK/设备、帧率/曝光、在线额外耗时或物理精度/抓取验收。
''')
    history=[]
    for p in sorted((RUN/'workers').glob('*/result.json')):
        value=json.loads(p.read_text())
        history.append(dict(path=str(p.relative_to(RUN)),status=value.get('status','passed' if value.get('passed') else 'failed'),
            cases=value.get('executed_cases',value.get('tests_run')),code_sha256=value.get('code_sha256'),
            final_acceptance=p==RUN/'workers/full_r4/result.json'))
    json_write(RUN/'checks/validation_history.json',history)
    write(RUN/'REMAINING.md','''# 剩余缺项与证据边界

| 项目 | 状态 | 后续所需 |
|---|---|---|
| 生产调用点与离线故障表达 | 候选已完成，模拟验收通过 | 当前在用分支仍旧版本；不把未部署记成上线 |
| 实际 SDK/ROS owner、真实高级 JSON 与消息连续性 | 未执行/未知 | 另行批准的候选部署与一次固定视角记录；本轮不连设备 |
| 实际已加载版本/运行路径、TF/accepted/命令发布者及时间一致性 | 未在线核验 | 启用前核对加载身份与完整上下文；不靠节点存活或配置存在推断 |
| 完整初始 SDK/区域滤波内部状态 | unknown | 观察器不强制 reset，不序列化 opaque SDK 状态；有事件也不承诺精确回放 |
| 边界 JSON 与逐帧真实设备参数 | 只有边界接口，逐帧新查询保持 unknown | 不把边界相同当成期间绝无外部修改的证明 |
| SDK 内部采集、ROS 发布者总数和订阅丢失 | unknown | 当前只对 owner 纳入窗口、publish API、观察回调、writer 分层计数；无证据不填传输丢失总数 |
| 异常时未返回的滤波中间输出 | unknown/不可捏造 | 保留已取得的原生输入和阶段，不合成伪处理帧 |
| 真实帧率、曝光、额外开销、反馈/TF 到达延迟 | 未实测 | 后续固定视角有限采样登记实际值；不以本轮 mock 用时替代 |
| 模型/Stage2/抓取质量 | 未执行 | 不在本次范围，不追加评价调用 |
| N/T 及 warmup/analysis 规则 | pending；30+150 未确认 | 用户明确确认后新建 confirmed 文件，不改 pending/旧证据 |
| 固定视角“不动”条件 | 尚未现场核对 | 需既有控制静止保持；脚本只停止记录，不制动、不发运动、不改运行锁 |

本轮从旧资料读取到的来源只证明旧时刻，不能作为本轮真实读回。没有发现能将某次读错误直接等同于未滤波的依据；本次修正的是记录语义和调用点。模拟的部分历史更新故障不证明旧 A/B 发生了跨视角泄漏。保留旧 A/B 原身份和未知项，不补造原序列或 replay。

当前外盘可用空间虽低于历史清理阈值，本次明确禁止修改旧资料，因此没有运行清理、上传或维护 worker。本交付只占用独立新目录的小型离线记录。
''')
    (RUN/'FUTURE_FIXED_VIEW.md').write_bytes((HERE/'FUTURE_FIXED_VIEW.md').read_bytes())
    fields=dict(schema='passive_wiring_field_status_v2',configuration='frozen camera YAML and passive defaults; not live confirmation',
        recorded_runtime_this_round='synthetic_fixture only',real_owner_sdk_readback='unknown_not_queried',
        source_publication_observer_writer='separate_namespaces',initial_sdk_history='unknown',
        exact_replay=False,leakage_proven=False,per_frame_advanced_readback='unknown_boundary_reference_only',
        source_admission_cutoff='explicit; drain reads excluded',budget_30_150='pending',deployment=False)
    json_write(RUN/'checks/fields_after_wiring.json',fields)
    write(RUN/'README.md',f'''# 被动 RGB-D 接线运行交付

候选生产接线与离线验收完成，默认关闭，未部署。旧源码、旧运行结果和实际生产 35 个冻结文件的 SHA/身份均核对保留。

- [结论与离线验收](OFFLINE_ACCEPTANCE.md) / [最终回执](FINAL_RECEIPT.json)
- [生产调用点差异](CALLPOINT_DIFF.md) / [原 SHA 与候选 SHA](diffs/source_sha_matrix.json)
- [源码 README]({HERE}/README.md) / [独立源码包](candidate_source.tar.gz) / [源码包 SHA](candidate_source.tar.gz.sha256)
- [剩余缺项](REMAINING.md) / [未来一次固定视角命令及停止条件](FUTURE_FIXED_VIEW.md)
- [102 项最终结果](workers/full_r4/result.json) / [5 份持久模拟现场](results/simulated_phase_examples_r3/result.json)
- [旧版及生产保留核验](checks/final_preservation.json) / [命令](logs/commands.jsonl)
- [资料 SHA](ARTIFACT_SHA256SUMS) / [封口](SEALED.json)

本轮未启动或连接 ROS、设备；未查询真实设备参数、采集、修改配置/运行锁或旧结果。完整网络、Stage2、抓取评价调用均为 0；无训练、安装、下载。30+150 未确认，真实硬件与在线性能保持未知。完成后停止。
''')
    source_files=manifest(HERE,HERE/'SOURCE_SHA256SUMS',{'SOURCE_SHA256SUMS','SOURCE_SHA256SUMS.sha256'})
    source_hash=sha((HERE/'SOURCE_SHA256SUMS').read_bytes())
    write(HERE/'SOURCE_SHA256SUMS.sha256',source_hash+'  SOURCE_SHA256SUMS\n')
    source_verified=verify_manifest(HERE,HERE/'SOURCE_SHA256SUMS')
    (RUN/'sources/SOURCE_SHA256SUMS').write_bytes((HERE/'SOURCE_SHA256SUMS').read_bytes())
    (RUN/'sources/SOURCE_SHA256SUMS.sha256').write_bytes((HERE/'SOURCE_SHA256SUMS.sha256').read_bytes())
    archive=RUN/'candidate_source.tar.gz'
    with archive.open('xb') as raw:
        with gzip.GzipFile(fileobj=raw,mode='wb',mtime=0) as gz:
            with tarfile.open(fileobj=gz,mode='w') as tar:
                for p in sorted(q for q in HERE.rglob('*') if q.is_file()):tar.add(str(p),arcname=HERE.name+'/'+str(p.relative_to(HERE)),recursive=False)
    archive_files=0
    with tarfile.open(str(archive),'r:gz') as tar:
        for member in tar:
            if not member.isfile():raise RuntimeError('unexpected source archive member')
            rel=Path(member.name).relative_to(HERE.name);raw=tar.extractfile(member).read()
            if sha(raw)!=sha((HERE/rel).read_bytes()):raise RuntimeError('archive source mismatch')
            archive_files+=1
    archive_hash=sha(archive.read_bytes());write(RUN/'candidate_source.tar.gz.sha256',archive_hash+'  candidate_source.tar.gz\n')
    with (RUN/'logs/commands.jsonl').open('a',encoding='utf-8') as f:
        f.write(json.dumps(dict(argv=[sys.executable,'-I','-B',str(Path(__file__).resolve())],cwd=str(HERE),
            includes='read-only SHA/git checks; diffs/reports; source tar byte-readback; new seals only'),ensure_ascii=False)+'\n')
        for name in ('simulated_phase_examples_r1','simulated_phase_examples_r2','simulated_phase_examples_r3'):
            f.write(json.dumps(dict(argv=['nice','-n','10','/usr/bin/python3','-I','-B',str(HERE/'export_passive_examples.py'),'--output',str(RUN/'results'/name)],
                cwd=str(HERE),result=str(RUN/'results'/name/'result.json'),logged_after_execution=True,
                completion='unsealed_timeout' if name.endswith('_r2') else 'complete'),ensure_ascii=False)+'\n')
    stat=os.statvfs('/media/zhuyupei/SanStand')
    receipt=dict(status='complete_candidate_wiring_and_offline_acceptance_only',code_dir=str(HERE),run_dir=str(RUN),
        source_manifest_sha256=source_hash,source_files_verified=source_verified,source_archive=str(archive),
        source_archive_sha256=archive_hash,archive_members_byte_verified=archive_files,final_suite=metrics,
        preservation=preservation,simulated_examples=5,real_device_evidence='unknown_not_collected',
        budget_30_150_confirmation='pending',
        actions=dict(ROS_started_or_connected=0,camera_started_or_connected=0,arm_started_or_connected=0,
            actual_device_parameter_queries=0,new_captures=0,new_complete_network_calls=0,Stage2_calls=0,grasp_evaluation_calls=0,
            training=0,installs=0,downloads=0,deployments=0,runtime_lock_changes=0,old_result_changes=0,preset_changes=0),
        disk_free_gib=stat.f_bavail*stat.f_frsize/1024**3,no_cleanup_performed=True,
        finished_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),stop_after_delivery=True)
    json_write(RUN/'FINAL_RECEIPT.json',receipt)
    artifact_files=manifest(RUN,RUN/'ARTIFACT_SHA256SUMS',{'ARTIFACT_SHA256SUMS','ARTIFACT_SHA256SUMS.sha256','SEALED.json'})
    artifact_hash=sha((RUN/'ARTIFACT_SHA256SUMS').read_bytes())
    write(RUN/'ARTIFACT_SHA256SUMS.sha256',artifact_hash+'  ARTIFACT_SHA256SUMS\n')
    artifact_verified=verify_manifest(RUN,RUN/'ARTIFACT_SHA256SUMS')
    json_write(RUN/'SEALED.json',dict(status='sealed',artifact_manifest_sha256=artifact_hash,
        files_readback_verified=artifact_verified,source_manifest_sha256=source_hash,source_archive_sha256=archive_hash,
        source_archive_members_byte_verified=archive_files,old_source_and_run_verified=True,
        production_35_files_unchanged=True,final_tests_passed=102,source_default_disabled=True,deployed=False,
        manifest_scope='all regular delivery files except ARTIFACT_SHA256SUMS, its SHA sidecar and this seal',
        stop_after_delivery=True))
    print(json.dumps(dict(status=receipt['status'],source_files=source_verified,artifact_files=artifact_verified,
        archive_sha256=archive_hash,artifact_manifest_sha256=artifact_hash,tests=102,run_dir=str(RUN)),ensure_ascii=False))


if __name__=='__main__':main()
