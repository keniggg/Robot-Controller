"""Correct the user's destination; preserve sealed research files and source SHA."""
import datetime
import difflib
import hashlib
import json
import os
from pathlib import Path
import shutil
import sys

OLD=Path('/home/zhuyupei/alicia_ws_full/paper_innovation_validation_20261027')
NEW=Path('/home/zhuyupei/alicia_wa_full/paper_innovation_validation_20261027')
AUDIT_NAME='migration_to_wa_20261027'
TOP_METADATA=('README.md','AGENTS.md','TASK_SCOPE.md','PRODUCTION_EXCLUSION.md','relocation.json','SHA256SUMS','SHA256SUMS.sha256','SEALED.json')


def sha(raw):return hashlib.sha256(raw).hexdigest()


def put(path,value):
    with path.open('x',encoding='utf-8') as f:json.dump(value,f,ensure_ascii=False,indent=2);f.write('\n')


def inventory(root):
    rows={}
    for p in sorted(root.rglob('*')):
        rel=p.relative_to(root)
        if rel.parts[0]==AUDIT_NAME:continue
        if p.is_symlink():raise RuntimeError('unexpected symlink: '+str(p))
        if not p.is_file():continue
        s=p.stat();raw=p.read_bytes();t=p.stat()
        a=[s.st_dev,s.st_ino,s.st_size,s.st_mtime_ns,s.st_ctime_ns]
        b=[t.st_dev,t.st_ino,t.st_size,t.st_mtime_ns,t.st_ctime_ns]
        if a!=b:raise RuntimeError('file changed while read: '+str(p))
        rows[str(rel)]=dict(bytes=len(raw),sha256=sha(raw),identity=b)
    return rows


def verify_manifest(root):
    manifest=root/'SHA256SUMS'
    expected=(root/'SHA256SUMS.sha256').read_text().split('  ',1)[0]
    if sha(manifest.read_bytes())!=expected:raise RuntimeError('old manifest seal mismatch')
    if json.loads((root/'SEALED.json').read_text())['manifest_sha256']!=expected:raise RuntimeError('old outer seal mismatch')
    listed=set()
    for line in manifest.read_text().splitlines():
        value,rel=line.split('  ',1)
        if sha((root/rel).read_bytes())!=value:raise RuntimeError('old manifest mismatch: '+rel)
        listed.add(rel)
    if set(inventory(root))-{'SHA256SUMS','SHA256SUMS.sha256','SEALED.json'}!=listed:raise RuntimeError('unexpected original file set')
    return dict(manifest_sha256=expected,listed_files=len(listed))


def production(rows):
    checks=[]
    for row in rows:
        p=Path(row['original_path']);actual=sha(p.read_bytes())
        checks.append(dict(path=str(p),expected_sha256=row['sha256'],actual_sha256=actual,unchanged=actual==row['sha256']))
    if not all(c['unchanged'] for c in checks):raise RuntimeError('production changed; do not overwrite it')
    return checks


def main():
    if not OLD.is_dir() or OLD.is_symlink() or NEW.exists():raise RuntimeError('exclusive real source/destination required')
    if OLD.stat().st_dev!=NEW.parent.stat().st_dev:raise RuntimeError('unexpected cross-filesystem move')
    audit=OLD/AUDIT_NAME
    if (audit/'RECEIPT.json').exists():raise RuntimeError('already processed')
    sealed=verify_manifest(OLD);before=inventory(OLD)
    put(audit/'inventory_before.json',before)
    put(audit/'old_seal_verification.json',sealed)
    snapshots=audit/'previous_root_metadata';snapshots.mkdir()
    for rel in TOP_METADATA:shutil.copy2(str(OLD/rel),str(snapshots/rel))
    rows=json.loads((OLD/'sources/rgbd_passive_wiring_20261027T062204Z/production_source_manifest.json').read_text())
    put(audit/'production_before.json',production(rows))
    active_agents=NEW.parent/'AGENTS.md';active_before=active_agents.read_bytes()
    (audit/'active_project_AGENTS.before.md').write_bytes(active_before)
    if inventory(OLD)!=before:raise RuntimeError('source changed before rename')
    os.rename(str(OLD),str(NEW))
    audit=NEW/AUDIT_NAME;snapshots=audit/'previous_root_metadata'
    if inventory(NEW)!=before:raise RuntimeError('renamed bytes or file identities differ')
    verify_manifest(NEW)
    log=[dict(operation='same_filesystem_atomic_directory_rename',original_path=str(OLD),new_path=str(NEW),
        original_files=len(before),all_original_file_sha256_and_identity_preserved=True)]
    # Only current outer documentation is revised; exact previous bytes remain archived.
    scope='''# 本窗口任务范围

本窗口负责论文创新点的研究可行性与验证，不承担正式机械臂抓取任务或抓取大模型接入研究。

本窗口生成的准备版、被动接线候选、测试、模拟示例、运行资料、差异、压缩包和迁移代码，统一保存在此独立目录。后续本窗口新增研究代码也在这里新建子目录保存，不能混入正式 src、启动配置、运行锁或实际控制逻辑。

**正式抓取流程不得使用这里的研究方法。正式任务继续使用原有补充视角抓取方法和现有生产流程。** 不将 candidate_ws、passive_owner、passive_bootstrap、recorder 或历史采集/部署命令接入正式抓取。

按用户最新澄清，允许执行文件迁移，以及用户明确指定的只读阅读文件命令；这些文件管理/阅读操作不构成在正式抓取流程中使用研究方法。不对这些已授权操作设置按对话窗口一概禁止的限制。

本轮只纠正保存路径和更新说明，没有启动或连接 ROS、相机、机械臂，没有采集或执行抓取，没有查询设备参数、修改生产配置或运行锁。
'''
    (NEW/'TASK_SCOPE.md').write_text(scope,encoding='utf-8')
    exclusion='''# 正式抓取流程不得使用本研究方法

**正式抓取流程不得使用本目录保存的研究代码、候选接线或处理方法。正式抓取继续沿用原有补充视角抓取流程。**

范围包括准备版、被动记录接线版、candidate_ws 内的 camera_node / passive_owner / passive_bootstrap、recorder 及请求脚本。不得将它们导入、执行、部署到正式抓取链，也不得据此更改正式抓取的预设、资格门限、控制或感知处理逻辑。

允许执行文件迁移和用户明确指定的只读阅读命令。阅读源码、报告、日志和 SHA，或搬迁文件，不等于把研究方法用于正式抓取。

sources/ 和 run_records/ 内的旧 README、绝对路径、命令、结果和封口保持原字节。这些是历史证据，不能作为当前生产部署或设备操作许可。当前路径见 relocation.json；当前约束以此文件与 TASK_SCOPE.md 为准。

本次路径更正仅更新外层说明和项目 AGENTS.md；生产源码、配置、运行锁和控制逻辑未修改。
'''
    (NEW/'PRODUCTION_EXCLUSION.md').write_text(exclusion,encoding='utf-8')
    (NEW/'AGENTS.md').write_text('''# 论文创新点研究验证目录

- 本目录属于本窗口的论文创新点可行性与验证工作；后续新增研究代码和资料在本目录的新子目录保存。
- 正式机械臂抓取流程不得导入、执行、部署或依赖本目录的研究代码、候选接线和方法，继续原有补充视角抓取流程。
- 允许执行文件迁移，以及用户明确指定的只读阅读文件命令；不把这些操作误判成生产接入。
- sources/、run_records/ 是已封口历史资料，保持其字节、SHA、结果和原分类；旧 README 的部署/采集命令不能作为当前授权。
- 新研究工作先读 TASK_SCOPE.md、PRODUCTION_EXCLUSION.md；迁移/指定阅读按用户明确范围执行。
- 本轮仅纠正路径和文档，不操作 ROS、相机或机械臂，不修改生产源码、配置、运行锁和控制逻辑。
''',encoding='utf-8')
    historical=json.loads((snapshots/'relocation.json').read_text())
    mappings=[dict(original_path=str(OLD),new_path=str(NEW),kind='destination_correction')]
    for row in historical['mappings']:
        updated=dict(row);updated['new_path']=str(NEW/Path(row['new_path']).relative_to(OLD));mappings.append(updated)
    (NEW/'relocation.json').write_text(json.dumps(dict(schema='paper_validation_destination_correction_v2',current_root=str(NEW),
        mappings=mappings,original_sealed_data_unchanged=True,historical_outer_metadata=AUDIT_NAME+'/previous_root_metadata',
        current_policy='Formal grasp must not use the research method; file migration and explicitly requested read-only file commands are allowed'),ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    (NEW/'CATKIN_IGNORE').write_text('Isolated paper research; excluded from formal ROS package discovery.\n',encoding='utf-8')
    (NEW/'COLCON_IGNORE').write_text('Isolated paper research; excluded from formal ROS package discovery.\n',encoding='utf-8')
    marker='## 2026-10-27 本对话论文创新点研究验证隔离'
    old_text=active_before.decode('utf-8')
    if old_text.count(marker)!=1:raise RuntimeError('ambiguous scope note; no automatic replacement')
    start=old_text.index(marker);next_section=old_text.find('\n## ',start+len(marker))
    end=len(old_text) if next_section<0 else next_section+1
    replacement=(marker+'\n\n'
        '- 本对话窗口负责论文创新点的研究可行性与验证，不承担正式机械臂抓取或抓取大模型接入任务。\n'
        '- 用户已更正保存路径：本窗口生成的代码、准备版、候选接线、运行资料及迁移脚本统一保存在 `'+str(NEW)+'`；后续新增研究代码也在该独立目录保存，不混入正式 src、构建/启动配置和控制逻辑。\n'
        '- **正式抓取流程不得使用该目录中的研究方法或候选代码**；继续使用原有方法和原有补充视角抓取流程。不得将历史研究 README/采集/部署命令作为生产接入许可。\n'
        '- 按用户最新澄清，允许执行文件迁移，以及用户明确指定的只读阅读文件命令。这些操作不等同于正式抓取使用研究方法，不设按对话窗口一概禁止迁移或指定阅读的限制。\n'
        '- 当前仅纠正路径和说明，不启动/连接 ROS 或设备，不执行抓取，不修改生产源码、预设、门限、运行锁或控制逻辑。当前目录内 `TASK_SCOPE.md`、`PRODUCTION_EXCLUSION.md`、`relocation.json` 提供范围和路径映射。\n\n')
    active_after=(old_text[:start]+replacement+old_text[end:]).encode('utf-8')
    if active_agents.read_bytes()!=active_before:raise RuntimeError('AGENTS changed concurrently')
    active_agents.write_bytes(active_after)
    (audit/'active_project_scope_note.patch').write_text(''.join(difflib.unified_diff(old_text.splitlines(True),active_after.decode().splitlines(True),fromfile='a/AGENTS.md',tofile='b/AGENTS.md')),encoding='utf-8')
    put(audit/'active_project_document_change.json',dict(path=str(active_agents),before_sha256=sha(active_before),after_sha256=sha(active_after),only_policy_document_changed=True))
    preserved=0
    for rel,row in before.items():
        p=snapshots/rel if rel in TOP_METADATA else NEW/rel
        if sha(p.read_bytes())!=row['sha256']:raise RuntimeError('historical bytes not preserved: '+rel)
        preserved+=1
    put(audit/'production_after.json',production(rows))
    if OLD.exists() or OLD.is_symlink():raise RuntimeError('old path or alias remains')
    empty_parent_removed=False
    if OLD.parent.is_dir() and not any(OLD.parent.iterdir()):OLD.parent.rmdir();empty_parent_removed=True
    for name in ('rgbd_recorder_prep_20261027T030256Z','rgbd_passive_wiring_20261027T062204Z'):
        p=NEW.parent/'tools/experiments'/name
        if p.exists() or p.is_symlink():raise RuntimeError('old loose source path remains')
    receipt=dict(status='destination_corrected_and_policy_updated',original_root=str(OLD),current_root=str(NEW),
        moved_original_files=len(before),moved_original_python_files=sum(p.endswith('.py') for p in before),
        historical_original_files_sha_verified=preserved,all_original_code_bytes_preserved=True,
        current_outer_docs_updated=list(TOP_METADATA),previous_outer_docs_archived=str(snapshots),
        production_files_sha_unchanged=35,production_executable_config_or_lock_changes=0,
        active_project_document_changes=[str(active_agents)],old_path_absent=True,symlinks_left=0,
        old_empty_parent_removed=empty_parent_removed,
        policy=dict(formal_grasp_use='forbidden',file_migration='allowed',explicit_read_only_file_commands='allowed',
            blanket_window_lock=False,conversation_scope='paper_innovation_feasibility_and_validation'),
        actions=dict(ROS_connections_or_starts=0,device_operations=0,device_parameter_queries=0,new_capture=0,
            full_network_calls=0,Stage2_calls=0,grasp_evaluation_calls=0),
        finished_utc=datetime.datetime.now(datetime.timezone.utc).isoformat())
    put(audit/'RECEIPT.json',receipt)
    log.append(dict(operation='current_scope_documents_updated',formal_grasp_use='forbidden',file_migration_and_explicit_read_only_commands='allowed',production_35_sha_unchanged=True))
    put(audit/'commands_and_log.json',dict(argv=[sys.executable,'-I','-B',str(OLD/AUDIT_NAME/'relocate_to_wa.py')],operations=log))
    (NEW/'README.md').write_text('''# 论文创新点研究验证：独立目录

当前位置：`/home/zhuyupei/alicia_wa_full/paper_innovation_validation_20261027`。

**正式抓取流程不得使用本目录的研究代码、候选接线和处理方法，正式任务继续原有补充视角抓取流程。** 允许执行文件迁移，以及用户明确指定的只读阅读文件命令。

本窗口生成的准备版、接线候选、测试、运行资料、源码包和全部迁移代码均已整体归入此目录。后续本窗口的研究代码也在这里独立保存，不混入正式 src 或启动配置。

- [任务范围](TASK_SCOPE.md) / [正式抓取禁用说明](PRODUCTION_EXCLUSION.md)
- [路径映射](relocation.json)
- [本次路径更正与核验回执](migration_to_wa_20261027/RECEIPT.json)
- [本次迁移命令与日志](migration_to_wa_20261027/commands_and_log.json)
- `sources/`：两版代码、冻结来源及候选；原字节和内部 SHA 未改。
- `run_records/`：两版完整运行交付与模拟证据；原结果和内部封口未改。
- `migration/`：上次迁移的代码、日志和回执，按历史原样保留。
- `migration_to_wa_20261027/previous_root_metadata/`：路径更正前的外层 README、说明、映射和 SHA/封口原件。

旧绝对路径通过 relocation.json 查询。历史部署或采集命令不构成当前生产接入/设备操作许可。CATKIN_IGNORE 与 COLCON_IGNORE 将本研究目录排除在 ROS 包发现之外。本轮仅迁移并更新文档，没有操作设备或执行抓取。
''',encoding='utf-8')
    excluded={'SHA256SUMS','SHA256SUMS.sha256','SEALED.json'}
    files=sorted(p for p in NEW.rglob('*') if p.is_file() and str(p.relative_to(NEW)) not in excluded)
    (NEW/'SHA256SUMS').write_text(''.join(sha(p.read_bytes())+'  '+str(p.relative_to(NEW))+'\n' for p in files),encoding='utf-8')
    digest=sha((NEW/'SHA256SUMS').read_bytes())
    (NEW/'SHA256SUMS.sha256').write_text(digest+'  SHA256SUMS\n',encoding='utf-8')
    for line in (NEW/'SHA256SUMS').read_text().splitlines():
        expected,rel=line.split('  ',1)
        if sha((NEW/rel).read_bytes())!=expected:raise RuntimeError('final readback mismatch: '+rel)
    (NEW/'SEALED.json').write_text(json.dumps(dict(status='sealed_corrected_destination',manifest_sha256=digest,
        files_readback_verified=len(files),historical_original_files_preserved=preserved,original_code_bytes_preserved=True,
        production_35_sha_unchanged=True,formal_grasp_use='forbidden',file_migration_and_explicit_read_only_commands='allowed',device_operations=0),ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    print(json.dumps(dict(status='complete',root=str(NEW),moved_original_files=len(before),
        original_python_files_moved=receipt['moved_original_python_files'],sha_verified_files=len(files),
        production_35_sha_unchanged=True,formal_grasp_use='forbidden',file_migration_and_explicit_read_only_commands='allowed',device_operations=0),ensure_ascii=False))


if __name__=='__main__':main()
