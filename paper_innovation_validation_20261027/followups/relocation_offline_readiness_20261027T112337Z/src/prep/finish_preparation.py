"""Write the offline preparation report, exact source diff and hash receipts."""
from pathlib import Path
import ast
import datetime
import difflib
import hashlib
import json
import os
import sys
import tarfile
import time

HERE=Path(__file__).resolve().parent
CONTEXT=json.loads((HERE/'context.json').read_text());RUN=Path(CONTEXT['run_dir'])


def sha(b):return hashlib.sha256(b).hexdigest()


def write(path,value):
    with path.open('x',encoding='utf-8') as f:
        f.write(value if isinstance(value,str) else json.dumps(value,ensure_ascii=False,indent=2)+'\n')


def main():
    raise RuntimeError('historical entrypoint disabled; use guarded post-relocation regression only')
    assert os.path.ismount('/media/zhuyupei/SanStand'),'SanStand unavailable; no fallback'
    start=time.monotonic()
    full=json.loads((RUN/'workers/full_r5/result.json').read_text())
    existing=json.loads((RUN/'results/existing_r2/result.json').read_text())
    synthetic=json.loads((RUN/'results/synthetic_contract_r1/result.json').read_text())
    assert full['status']=='passed' and full['test_files']==8 and full['executed_cases']==53
    assert not full['missing_cases'] and not full['duplicate_case_count']
    assert existing['status']==synthetic['status']=='passed' and existing['checked_frames']==9
    assert not existing['source_identity_changes']
    assert len(existing['files'])==324
    changed=[]
    for r in CONTEXT['source_provenance']:
        if sha(Path(r['original_path']).read_bytes())!=r['sha256'] or sha(Path(r['copied_path']).read_bytes())!=r['sha256']:
            changed.append(r['original_path'])
    assert not changed,'original collector/request source changed; no replacement'
    assert sha(Path(CONTEXT['archive_path']).read_bytes())==CONTEXT['archive_sha256']
    for name,value in full['code_sha256'].items():
        assert sha((HERE/name).read_bytes())==value,'tested code changed: '+name
    workers=[json.loads((Path(r['output'])/'result.json').read_text()) for r in full['worker_runs']]
    assert not any(r['prohibited_modules_loaded'] for r in workers)
    worker_cpu=sum(r['process_cpu_sec'] for r in workers)
    memory=[r['process_status_memory']['VmHWM'] for r in workers]
    histories=[]
    for p in sorted((RUN/'workers').glob('full_r*/result.json')):
        d=json.loads(p.read_text());histories.append({k:d[k] for k in ('status','expected_cases','executed_cases','failed_test_files','measured_wall_sec')})
        histories[-1]['run']=p.parent.name
    write(RUN/'checks/validation_history.json',histories)
    write(RUN/'checks/guard_diagnostic_note.json',dict(
        issue='Python3.8 uuid/platform optionally attempts local uname -p; initial devnull refusal masked it. After devnull was allowed, RuntimeError denied process creation and caused full_r3 import errors.',
        correction='Guard denies process creation with OS-style PermissionError; platform treats optional processor-name probe as unavailable. No subprocess is allowed by this correction.',
        failed_run='full_r3',failed_run_did_not_execute_requested_test_cases=True,
        final_run='full_r5',old_files_modified=False,hardware_or_network_action_executed=False))
    fields=[
      ('six_same_capture_planes','离线完成','复用upstream.validate，同源stamp/activation/SDK帧号/像素hash；逐平面capture_id；原生与实际处理后分开'),
      ('K_distortion_units_frames_domains','离线完成','每平面K、畸变、米/单位、光学轴与ROS header分列；数值有效掩码与可观察画布分列；缺域明确unknown'),
      ('SDK_identity_and_time','离线完成','原SDK帧号、时间戳、域、实际fps与宿主源戳含义保留，不推断曝光校准'),
      ('configuration_and_advanced_readback','适配格式完成；真实生产者接入未完成','配置值与同次owner读回分列；高级JSON保留原字节/文件SHA及独立语义SHA；无证据unknown'),
      ('filter_owner_epoch_reset_qualification','适配格式完成；真实生产者接入未完成','evidence.py校验capture/SDK帧号绑定；资格按已有同读regional证据保存；不由activation推断epoch，不执行reset'),
      ('all_input_drop_write_counts','观察端离线完成；源端接入未完成','有限队列溢出、孤立/重复消息、坏绑定、写失败全部记账；ProducerJournal接收接受/拒绝/read_error/发布drop；源计数不由已写帧数推断'),
      ('file_hash_and_seal','离线完成','复用原Writer排他写与读回SHA；逐帧manifest、会话manifest与SEALED独立核验；写失败无成功封口'),
      ('budget_30_150','保持待确认','不自动使用180；原提案只保留建议，真实入口在确认前返回NOT_STARTED；模拟小预算不是实际预算'),
      ('same_input_comparison','保留契约','只记录/校验冻结输入；未调用任何比较模型、Stage2或抓取评价器'),
      ('live_context_and_performance','未完成','未来观察入口还需接回原采集器TF/实际反馈/连续命令等伴随证据，并验证实时吞吐/反馈/UI预算；本次不运行该入口')]
    after=[dict(field=a,status=b,detail=c) for a,b,c in fields]
    write(RUN/'checks/fields_after_implementation.json',after)
    write(HERE/'FIELDS_AFTER.md','# 离线适配后字段状态\n\n|字段|状态|说明|\n|---|---|---|\n'+
        '\n'.join('|%s|%s|%s|'%x for x in fields)+'\n')
    unfinished=[
      '生产camera owner同读观察接口尚未接入或部署。完整高级参数真实读回、owner/epoch/reset及当前实例配置在缺证时仍unknown；evidence.py只绑定明确提供的字段。',
      '现有ROS发布前的SDK拒绝/错误/异步发布丢弃及其原始输入不能由订阅器恢复。ProducerJournal边界已离线验证，实际生产者事件/全部输入接口尚未接入。',
      '完整初始SDK滤波状态与连续历史未证明，既有稀疏资料没有变成精确滤波回放。本次也未实现或执行该回放。',
      '未来live_once观察入口需要与原采集器TF、实际反馈、连续命令及标定副本的伴随流完整接线；现有旧帧的这些原文已保留。不能把当前原型当作已完成全部现场协议。',
      '30预热+150分析仍是待确认建议；实际确认帧数、场景/视角及日志目录在后续授权时另定。本次没有预建真实采集会话。',
      '15fps真实采集、磁盘/队列压力、相机和反馈到达时效、上位机流畅度、实际SDK高级参数查询代价均未做硬件验收。模拟结果不算物理精度或部署通过。']
    write(HERE/'UNFINISHED.md','# 未完成项：仅列计划，不执行\n\n'+'\n\n'.join(str(i+1)+'. '+x for i,x in enumerate(unfinished))+'\n')
    command='''# 未来单次实际采集命令：本次不执行

前提：用户另行授权ROS订阅/实际采集，确认预算，并补齐UNFINISHED.md中的生产侧证据与伴随流接线。当前入口是待验收原型；既有节点必须由用户既定流程准备，命令不启动相机或机械臂、不切预设。来源模式不同只记录差异，不改设置。

将确认后的整数预算另存为capture_plan.confirmed.json，字段至少包含confirmation="confirmed"、warmup_pairs、analysis_pairs、target_mode和target_preset。不要直接将建议30/150写成已确认。准备全新场景父目录和SanStand日志目录；这些准备步骤本次也不执行。

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /usr/bin/python3 -I -B "CODE/live_once.py" \\
  --plan "CODE/capture_plan.confirmed.json" \\
  --output "/home/zhuyupei/alicia_wa_full/picture/rgbd_upstream_sessions/scene_NEW_CONFIRMED_ID/view_A" \\
  --log-root "/media/zhuyupei/SanStand/实验记录/Robot-Controller/maintenance/NEW_CONFIRMED_CAPTURE/ros_log" \\
  --allow-existing-ros-subscription --timeout-sec 60
```

代码中的pending计划会在任何ROS导入前返回NOT_STARTED；不自动取180帧。确认后按首批收到的RGB事件固定边界，保留预热和分析全部输入，未完整匹配不挑后续容易帧替代。原生/处理后分开，实际source counters和初始状态缺失时unknown。失败停止，不自动改条件再试。不声称帧或相邻像素独立。
'''.replace('CODE',str(HERE))
    write(HERE/'FUTURE_SINGLE_CAPTURE.md',command)
    write(RUN/'future_single_capture_command.md',command)
    report='''# unknown + high_accuracy 统一采集：离线记录器准备

2026-10-26（America/Los_Angeles）。任务来自用户明确要求执行的NEXT_CODEX_zh.txt；采用项目新独立目录，不改旧分支或生产入口。原完整审查包SHA为{archive_sha}，564个成员均按原562项SHA及两个原校验文件读回；既有审查和协议未改写。

源码目录：{code}

实验、命令、日志及验收目录：{run}

已先输出实现前字段清单，再实现记录适配器。复用现有dual_view_rgbd_capture.py的Writer/精度保留解析和upstream_depth.validate/save_array；仅调用既有geometry_helpers的有效性/画布位图函数。原staged采集器以文本留档，其2..30等原约束没有被修改。没有导入执行ROS/SDK节点入口、生产控制、拟合/感知或评价服务。

新增字段和流程：同一capture_id的四个上游平面及实际processed RGB/深度、逐平面模型/畸变/单位/坐标与有效域、原SDK帧号/时钟、配置与实际读回分列、可选且严格绑定的原字节高级JSON、owner/epoch/资格/reset记录，以及观察端和生产者端分离的计数。缺完整证据保留unknown。私有owner标记不被写成硬件精度依据。

当前完整离线适配器回归：8文件、8个独立worker、{cases}/{cases}项通过；用例无遗漏、无重复、无跳过。实测总耗时{wall:.6f}s，worker进程CPU总计{cpu:.6f}s，逐worker VmHWM为{memory}。每进程BLAS/OMP1线程，nice10；启动前核验CPU配额、内存、IO压力及既有在线节点负载并预留4个可用CPU。这不是8核占满、提速倍数或整仓库回归/现场反馈时效结论。

有限真实旧资料验收：按原索引预声明first/middle/last，共三段9帧；324个原文件身份保持不变，原帧manifest锚定于审查清单并逐文件核验。六个平面逐字节/原ROS消息/NPY一致，零值和dtype原样保留。实测离线耗时{saved_wall:.6f}s、进程CPU{saved_cpu:.6f}s。原模式carton + saved_baseline保留，没有改成unknown/high_accuracy；owner/高级参数缺失保持unknown。更早processed-only旧帧被拒绝，没有替代成native。

模拟验收全部明确标记synthetic_fixture。可检查示例含4个源端事件（2接受、1拒绝、1read_error；1发布、1发布drop）和两个直接记录的接受输入，另含队列溢出和缺状态样例；源计数不由写入数反推。模拟输入不得重新标为真实/旧实采，精确滤波回放与物理精度字段始终false。零值保留验收是记录前后数据一致性，不是SDK滤波性能试验。

验证历史均保留。full_r3因加严守卫时Python3.8可选uname探测被RuntimeError阻断而导入失败，没有执行其52个目标用例；未记为通过。现守卫以OS式PermissionError拒绝同一个可选探测，外部进程仍未创建；/dev/null仅是进程内输出汇，不是存储回退。最终full_r5通过。较早full_r1/r2/r4仅按各自冻结版本保留，不覆盖最终结论。

生产侧真实同读owner/高级参数/全源事件，以及未来入口的完整TF/反馈/命令伴随流尚未接入或部署；实际连续采集与时效仍未验收。见UNFINISHED.md及字段前后表。30+150保持待确认；只提供未来单次命令，当前pending计划在ROS导入前停止。没有使用该建议选帧，也没有独立样本声明。

新增完整网络推理、网络访问、Stage2、抓取评价器、训练/安装/下载、节点/设备启动、运行锁修改、配置修改及部署均0。已有运行节点保持运行，未被本任务重启、失能或改温度策略。所有离线实验资料直接SanStand，不回退系统盘。完成后停止。
'''.format(archive_sha=CONTEXT['archive_sha256'],code=HERE,run=RUN,cases=full['executed_cases'],
        wall=full['measured_wall_sec'],cpu=worker_cpu,memory=', '.join(memory),
        saved_wall=existing['wall_elapsed_sec'],saved_cpu=existing['process_cpu_sec'])
    write(RUN/'PREPARATION_REPORT.md',report)
    write(HERE/'README.md','''# 离线RGB-D记录适配器（未部署）

本目录独立于生产入口，仅准备/验证记录字段。实验结果见[准备报告](REPORT)。

- [实现前字段](FIELDS_BEFORE.md) / [实现后字段](FIELDS_AFTER.md)
- [六平面/模型/同读证据绑定](frames.py) / [冻结的原采集器工具](frozen_helpers.py)
- [计数、排他写入和封口](recorder.py) / [接受与拒绝事件日志边界](producer_events.py)
- [owner与高级参数字段输入](evidence.py) / [有界同戳组帧](transport.py)
- [明确标注的模拟夹具](fixtures.py) / [8文件离线回归](tests/)
- [待确认采集预算](capture_plan.json) / [未来单次命令，仅计划](FUTURE_SINGLE_CAPTURE.md)
- [未完成项](UNFINISHED.md) / [源码SHA清单](SOURCE_SHA256SUMS)

复用的旧采集器未修改；原生、对齐未滤波、未滤波校正与实际处理后输入分开。缺owner/epoch/高级参数或源端总计数时保留unknown，绝不反推或填零。30预热+150分析仍待确认。未来live_once.py入口未运行，其生产侧证据及伴随流仍待接线/实际验收；当前不能据离线通过认定现场协议已完成。

离线复查只使用run_offline_suite.py或check_existing_samples.py，输出新名称且日志直接SanStand。worker内禁止ROS/SDK/模型导入、网络及子进程，文件写入仅限独立外盘worker目录。保存的历史源码/参考入口不执行。模拟不是实物数据、滤波回放或精度验收。
'''.replace('REPORT',str(RUN/'PREPARATION_REPORT.md')))
    diffs=[]
    for p in sorted(HERE.rglob('*')):
        if p.is_file() and p.suffix in ('.py','.json','.md') and p.parts[len(HERE.parts)] not in ('vendor','reference'):
            diffs.extend(difflib.unified_diff([],p.read_text().splitlines(True),fromfile='/dev/null',tofile=str(p.relative_to(HERE))))
    write(RUN/'adapter_changes.patch',''.join(diffs))
    for p in HERE.rglob('*.py'):ast.parse(p.read_text(),filename=str(p))
    entries=[]
    for p in sorted(HERE.rglob('*')):
        if p.is_file():entries.append((str(p.relative_to(HERE)),sha(p.read_bytes())))
    write(HERE/'SOURCE_SHA256SUMS',''.join(h+'  '+n+'\n' for n,h in entries))
    source_seal=sha((HERE/'SOURCE_SHA256SUMS').read_bytes())
    write(HERE/'SOURCE_SHA256SUMS.sha256',source_seal+'  SOURCE_SHA256SUMS\n')
    archive=RUN/'adapter_source.tar.gz'
    with tarfile.open(archive,'w:gz') as t:t.add(HERE,arcname=HERE.name)
    archive_sha=sha(archive.read_bytes())
    write(RUN/'adapter_source.tar.gz.sha256',archive_sha+'  adapter_source.tar.gz\n')
    with tarfile.open(archive,'r:gz') as t:
        members=[m for m in t if m.isfile()]
        for m in members:
            relative=m.name[len(HERE.name)+1:]
            assert sha(t.extractfile(m).read())==sha((HERE/relative).read_bytes())
    write(RUN/'checks/source_snapshot_verification.json',dict(files_verified=len(members),source_SHA256SUMS_sha256=source_seal,
         adapter_archive_sha256=archive_sha,all_member_bytes_match=True))
    receipt=dict(status='offline_preparation_complete',code_dir=str(HERE),run_dir=str(RUN),
        source_archive=str(archive),source_archive_sha256=archive_sha,source_SHA256SUMS_sha256=source_seal,
        complete_adapter_suite=dict(run='full_r5',workers=8,files=8,passed_cases=53,missing=0,duplicates=0,
            wall_sec=full['measured_wall_sec'],worker_process_cpu_sec=worker_cpu),
        saved_data_check=dict(run='existing_r2',frames=9,source_files=324,source_changes=0),
        simulation_marking_verified=True,missing_fields_remain_unknown=True,
        budget_30_150='pending_not_used_for_selection',producer_integration_deployed=False,
        actual_capture_performed=False,physical_accuracy_verified=False,exact_filter_replay_performed=False,
        global_repository_regression_claimed=False,prior_failed_import_run_preserved=True,
        unfinished_items=unfinished,old_collector_sources_unchanged=True,old_audit_archive_unchanged=True,
        forbidden_actions=CONTEXT['forbidden_actions'],finished_utc=datetime.datetime.now(datetime.timezone.utc).isoformat())
    write(RUN/'FINAL_RECEIPT.json',receipt)
    write(RUN/'README.md','# 离线记录器准备交付\n\n'+
        '- [报告](PREPARATION_REPORT.md) / [最终回执](FINAL_RECEIPT.json)\n'+
        '- [源码目录]('+str(HERE/'README.md')+') / [可转存源码快照](adapter_source.tar.gz) / [SHA](adapter_source.tar.gz.sha256)\n'+
        '- [实现前字段](checks/fields_before_implementation.json) / [实现后字段](checks/fields_after_implementation.json)\n'+
        '- [最终完整离线回归](workers/full_r5/result.json) / [9帧旧资料验收](results/existing_r2/result.json)\n'+
        '- [明确模拟示例](results/synthetic_contract_r1/result.json) / [差异](adapter_changes.patch)\n'+
        '- [未来单次命令，未执行](future_single_capture_command.md) / [命令日志](logs/commands.jsonl)\n'+
        '- [验证历史](checks/validation_history.json) / [守卫问题及修正](checks/guard_diagnostic_note.json)\n\n'+
        '离线准备已完成；生产端真实证据接入、预算确认和硬件验收仍按报告列为未完成。没有部署、补采或精确滤波回放。\n')
    with (RUN/'logs/commands.jsonl').open('a',encoding='utf-8') as f:
        f.write(json.dumps({'argv':[sys.executable,'-I','-B',str(Path(__file__).resolve())],
            'cwd':os.getcwd(),'result':str(RUN/'FINAL_RECEIPT.json')},ensure_ascii=False)+'\n')
    artifact_entries=[]
    for p in sorted(RUN.rglob('*')):
        if p.is_file():artifact_entries.append((str(p.relative_to(RUN)),sha(p.read_bytes())))
    write(RUN/'ARTIFACT_SHA256SUMS',''.join(h+'  '+n+'\n' for n,h in artifact_entries))
    artifact_seal=sha((RUN/'ARTIFACT_SHA256SUMS').read_bytes())
    write(RUN/'ARTIFACT_SHA256SUMS.sha256',artifact_seal+'  ARTIFACT_SHA256SUMS\n')
    assert all(sha((RUN/n).read_bytes())==h for n,h in artifact_entries)
    assert all(sha((HERE/n).read_bytes())==h for n,h in entries)
    print(json.dumps(dict(status='offline_preparation_complete',code_dir=str(HERE),run_dir=str(RUN),
        passed_cases=53,workers=8,saved_frames_checked=9,artifact_files=len(artifact_entries),
        artifact_SHA256SUMS_sha256=artifact_seal,source_snapshot_sha256=archive_sha,
        finalization_wall_sec=time.monotonic()-start,actual_capture_performed=False),ensure_ascii=False))


if __name__=='__main__':main()
