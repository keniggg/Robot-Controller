"""User-authorized relocation of sealed research artifacts; never import them."""
import datetime
import difflib
import hashlib
import json
import os
from pathlib import Path
import shutil
import stat
import sys
import time

ROOT=Path(__file__).resolve().parents[1]
MIG=ROOT/'migration'
ACTIVE=Path('/home/zhuyupei/alicia_wa_full')
SAN=Path('/media/zhuyupei/SanStand')
NAMES=('rgbd_recorder_prep_20261027T030256Z','rgbd_passive_wiring_20261027T062204Z')
PLAN=[dict(kind='source',old=ACTIVE/'tools/experiments'/name,new=ROOT/'sources'/name) for name in NAMES]
PLAN += [dict(kind='run_record',old=SAN/'实验记录/Robot-Controller/maintenance'/name,new=ROOT/'run_records'/name) for name in NAMES]


def sha(raw):return hashlib.sha256(raw).hexdigest()


def write_json(path,value):
    with path.open('x',encoding='utf-8') as f:json.dump(value,f,ensure_ascii=False,indent=2);f.write('\n')


def note(event,**values):
    row=dict(utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),event=event,**values)
    with (MIG/'commands_and_log.jsonl').open('a',encoding='utf-8') as f:f.write(json.dumps(row,ensure_ascii=False)+'\n')
    print(json.dumps(row,ensure_ascii=False),flush=True)


def identity(p):
    s=p.lstat()
    return [s.st_dev,s.st_ino,s.st_size,s.st_mtime_ns,s.st_ctime_ns]


def inventory(root):
    out={}
    if root.is_symlink() or not root.is_dir():raise RuntimeError('expected real directory: '+str(root))
    for p in sorted(root.rglob('*')):
        if p.is_symlink():raise RuntimeError('unexpected symlink: '+str(p))
        if p.is_dir():continue
        if not stat.S_ISREG(p.lstat().st_mode):raise RuntimeError('unexpected special file: '+str(p))
        before=identity(p);raw=p.read_bytes();after=identity(p)
        if before!=after:raise RuntimeError('source changed while hashing: '+str(p))
        out[str(p.relative_to(root))]=dict(bytes=len(raw),sha256=sha(raw),identity=after)
    return out


def equivalent(a,b,require_identity=False):
    if set(a)!=set(b):return False
    for name,row in a.items():
        if (row['bytes'],row['sha256'])!=(b[name]['bytes'],b[name]['sha256']):return False
        if require_identity and row['identity']!=b[name]['identity']:return False
    return True


def original_seal(root,kind):
    filename='SOURCE_SHA256SUMS' if kind=='source' else 'ARTIFACT_SHA256SUMS'
    path=root/filename;expected=(root/(filename+'.sha256')).read_text().split('  ',1)[0].strip()
    if sha(path.read_bytes())!=expected:raise RuntimeError('manifest seal mismatch: '+str(path))
    count=0
    for line in path.read_text().splitlines():
        digest,rel=line.split('  ',1)
        relpath=Path(rel)
        if relpath.is_absolute() or '..' in relpath.parts:raise RuntimeError('invalid manifest path')
        if sha((root/rel).read_bytes())!=digest:raise RuntimeError('manifest mismatch: '+str(root/rel))
        count+=1
    return dict(filename=filename,manifest_sha256=expected,listed_files_verified=count)


def open_files(roots):
    opened=[];unknown=[]
    for d in Path('/proc').iterdir():
        if not d.name.isdecimal() or int(d.name)==os.getpid():continue
        try:
            for fd in (d/'fd').iterdir():
                try:target=Path(os.readlink(str(fd)))
                except (OSError,ValueError):continue
                for root in roots:
                    try:target.relative_to(root)
                    except ValueError:continue
                    opened.append(dict(pid=int(d.name),fd=fd.name,target=str(target)))
        except PermissionError:unknown.append(int(d.name))
        except FileNotFoundError:pass
    return dict(open_descriptors_in_scope=opened,inaccessible_pids=unknown,
        scope='passive /proc scan; inaccessible descriptors remain unknown; file seals and source identities are also checked')


def production_check(rows):
    result=[]
    for row in rows:
        p=Path(row['original_path']);current=sha(p.read_bytes()) if p.is_file() else None
        result.append(dict(path=str(p),expected_sha256=row['sha256'],actual_sha256=current,unchanged=current==row['sha256']))
    if not all(row['unchanged'] for row in result):raise RuntimeError('production source differs; never restore by guessing')
    return result


def exact_reference_check(rows):
    tokens=[name.encode() for name in NAMES]+[b'passive_bootstrap',b'passive_observer',b'PassiveRuntime']
    matches=[]
    for row in rows:
        p=Path(row['original_path']);raw=p.read_bytes()
        if any(token in raw for token in tokens):matches.append(str(p))
    if matches:raise RuntimeError('research wiring reference in scoped production source: '+repr(matches))
    return dict(scoped_files=len(rows),research_wiring_references=[],live_configuration_queried=False)


def remove_verified_original(root,target,expected):
    if not equivalent(expected,inventory(root),True):raise RuntimeError('original changed before removal')
    for rel,row in expected.items():
        p=root/rel;q=target/rel
        before=identity(p)
        if before!=row['identity'] or sha(p.read_bytes())!=row['sha256'] or identity(p)!=before:
            raise RuntimeError('original identity changed; no removal: '+str(p))
        if sha(q.read_bytes())!=row['sha256']:raise RuntimeError('target changed; no removal: '+str(q))
        p.unlink()
        with (MIG/'original_removal_receipts.jsonl').open('a',encoding='utf-8') as f:
            f.write(json.dumps(dict(original_path=str(p),new_path=str(q),bytes=row['bytes'],sha256=row['sha256'],
                operation='unlink_verified_source_after_cross_filesystem_copy',original_file_identity=before),ensure_ascii=False)+'\n')
    for p in sorted((q for q in root.rglob('*') if q.is_dir()),key=lambda q:len(q.parts),reverse=True):p.rmdir()
    root.rmdir()  # Refuse to remove any unlisted new file.


def main():
    start=time.monotonic()
    if ROOT.is_symlink() or not ROOT.is_dir():raise RuntimeError('new physical destination required')
    if not os.path.ismount(str(SAN)):raise RuntimeError('SanStand absent; no fallback')
    if (ROOT/'SEALED.json').exists():raise RuntimeError('relocation already sealed')
    note('begin',argv=[sys.executable,'-I','-B',str(Path(__file__).resolve())],
        cwd=os.getcwd(),authorized_scope='relocate prior two research versions and their generated records; no hardware; formal grasp uses original supplementary-view method')
    production_rows=json.loads((PLAN[1]['old']/'production_source_manifest.json').read_text())
    before_production=production_check(production_rows)
    write_json(MIG/'production_before.json',before_production)
    refs=exact_reference_check(production_rows)
    write_json(MIG/'production_reference_check.json',refs)
    fd=open_files([r['old'] for r in PLAN]);write_json(MIG/'open_files_before.json',fd)
    if fd['open_descriptors_in_scope']:raise RuntimeError('open source file; no movement')
    initial={};seals={}
    for row in PLAN:
        name=str(row['old']);seals[name]=original_seal(row['old'],row['kind'])
        initial[name]=inventory(row['old'])
        note('verified_original',path=name,files=len(initial[name]),bytes=sum(v['bytes'] for v in initial[name].values()))
    write_json(MIG/'inventory_before.json',initial);write_json(MIG/'original_seals_before.json',seals)
    statv=os.statvfs(str(ROOT));required=sum(v['bytes'] for row in PLAN if row['kind']=='run_record' for v in initial[str(row['old'])].values())
    if statv.f_bavail*statv.f_frsize<required+128*1024**2:raise RuntimeError('insufficient destination space')
    # Stage cross-filesystem copies before moving/removing any original.
    for row in PLAN:
        if row['kind']!='run_record':continue
        stage=row['new'].with_name('.'+row['new'].name+'.copying')
        row['stage']=stage
        shutil.copytree(str(row['old']),str(stage),copy_function=shutil.copy2)
        if not equivalent(initial[str(row['old'])],inventory(stage)):raise RuntimeError('staged copy mismatch')
        if not equivalent(initial[str(row['old'])],inventory(row['old']),True):raise RuntimeError('source changed during copy')
        original_seal(stage,row['kind']);note('verified_staged_copy',original=str(row['old']),stage=str(stage))
    # Same-filesystem renames preserve the source file bytes and inode identities.
    for row in PLAN:
        if row['kind']!='source':continue
        if row['old'].stat().st_dev!=ROOT.stat().st_dev:raise RuntimeError('unexpected source filesystem')
        if row['new'].exists():raise RuntimeError('destination already exists')
        if not equivalent(initial[str(row['old'])],inventory(row['old']),True):raise RuntimeError('source changed before rename')
        os.rename(str(row['old']),str(row['new']))
        if not equivalent(initial[str(row['old'])],inventory(row['new'])):raise RuntimeError('renamed source mismatch')
        original_seal(row['new'],row['kind']);note('renamed_source',original=str(row['old']),new=str(row['new']))
    production_check(production_rows)
    fd=open_files([r['old'] for r in PLAN if r['kind']=='run_record']);write_json(MIG/'open_files_before_remove.json',fd)
    if fd['open_descriptors_in_scope']:raise RuntimeError('run record opened; no source removal')
    for row in PLAN:
        if row['kind']!='run_record':continue
        if row['new'].exists():raise RuntimeError('run destination already exists')
        os.rename(str(row['stage']),str(row['new']))
        remove_verified_original(row['old'],row['new'],initial[str(row['old'])])
        note('completed_cross_filesystem_move',original=str(row['old']),new=str(row['new']))
    moved=[];final_seals={}
    for row in PLAN:
        expected=initial[str(row['old'])];actual=inventory(row['new'])
        if row['old'].exists() or row['old'].is_symlink():raise RuntimeError('old path still present')
        if not equivalent(expected,actual):raise RuntimeError('final inventory mismatch')
        final_seals[str(row['new'])]=original_seal(row['new'],row['kind'])
        moved.append(dict(kind=row['kind'],original_path=str(row['old']),new_path=str(row['new']),
            files=len(expected),bytes=sum(r['bytes'] for r in expected.values()),all_file_sha256_preserved=True,
            old_path_absent=True,no_symlink_or_alias_left=True))
    write_json(MIG/'original_seals_after.json',final_seals)
    write_json(ROOT/'relocation.json',dict(schema='isolated_paper_research_relocation_v1',mappings=moved,
        content_policy='Original sealed bytes, README, commands, SHA and results are unchanged; historical absolute paths map by longest matching original_path prefix. Historical deployment/capture instructions are superseded by PRODUCTION_EXCLUSION.md.',
        historical_commands_not_authorized_for_production=True))
    scope='''# 本对话任务范围

本对话窗口只负责论文创新点的研究可行性、方法验证和证据整理，不承担正式机械臂抓取任务或抓取大模型接入研究。

研究源码、候选接线、模拟故障、离线验收及其记录已迁入此独立目录。不得把这些实验方法、候选 camera owner、被动 recorder、历史 deployment/capture 命令接入正式抓取。不得从在用 alicia_wa_full 建符号链接、设置搜索路径或自动导入本目录。

正式机械臂抓取继续使用原有方法和原有补充视角抓取流程，不能以本次论文验证为由替换抓取源代码、预设、资格门限或控制逻辑。新研究需求先在本目录独立实现和验证；涉及生产接入或硬件的变更，必须有另行明确指令。

用户本轮已明确选择：仅迁移并注明继续用原流程，本轮不操作设备。没有启动或连接 ROS、相机、机械臂，没有采集、抓取、真实参数查询、模型/Stage2/抓取评价调用，也没有修改运行锁。
'''
    (ROOT/'TASK_SCOPE.md').write_text(scope,encoding='utf-8')
    exclusion='''# 正式抓取禁用本实验方法

**正式机械臂抓取任务不得使用本目录保存的实验方法。继续沿用原有补充视角抓取方法和现有生产流程。**

禁用范围包含 rgbd_recorder_prep_20261027T030256Z、rgbd_passive_wiring_20261027T062204Z、candidate_ws 内的候选 camera_node / passive_owner / passive_bootstrap，以及相关 recorder、请求票据和历史采集/部署命令。这些文件仅保留作论文创新点的独立研究验证与问题回溯，不构成生产部署许可。

sources/ 和 run_records/ 中的旧 README、context.json、命令、绝对路径与封口按原字节保留，因此其中曾出现的“生产候选”“未来采集命令”是历史材料，不能照着用于正式抓取。relocation.json 提供原路径到当前路径的映射；此禁用说明与 TASK_SCOPE.md 是当前约束。

实际抓取源码、启动配置、控制逻辑和运行锁未由迁移修改。唯一在用项目内的持久改动是 AGENTS.md 的本窗口任务隔离说明，供以后交接避免误用；不影响程序执行。
'''
    (ROOT/'PRODUCTION_EXCLUSION.md').write_text(exclusion,encoding='utf-8')
    (ROOT/'AGENTS.md').write_text('''# 论文创新点验证隔离目录

- 先读 TASK_SCOPE.md 与 PRODUCTION_EXCLUSION.md。
- 本目录只用于论文创新点可行性与离线验证，不负责正式机械臂抓取或抓取大模型接入。
- 正式抓取不得导入、部署或调用本目录方法，继续原有补充视角流程。
- sources/、run_records/ 为迁入的封口资料，保持原字节和 SHA；后续实验新建目录，不覆盖。
- 历史 README/脚本中的生产接线或采集命令已被当前禁用说明覆盖，不能当成当前授权。
- 本轮仅迁移，不操作 ROS 或设备；不得顺手修改实际 alicia_wa_full 的源码、配置、运行锁或旧记录。
''',encoding='utf-8')
    # Persist only the requested separation policy in the active project's agent document.
    agents=ACTIVE/'AGENTS.md';old=agents.read_bytes()
    (MIG/'active_project_AGENTS.before.md').write_bytes(old)
    marker='## 2026-10-27 本对话论文创新点研究验证隔离'
    if marker in old.decode('utf-8'):raise RuntimeError('scope marker unexpectedly present')
    addition=('\n\n'+marker+'\n\n'
        '- 本对话窗口只做论文创新点的研究可行性与验证，不承担正式机械臂抓取或抓取大模型接入任务。\n'
        '- 本次记录器准备版、被动接线版及对应运行交付已移出本项目，独立保存在 `'+str(ROOT)+'`；没有旧路径符号链接或自动导入。\n'
        '- **正式机械臂抓取不得使用这些实验方法**（含 candidate_ws、passive_owner、passive_bootstrap 与 recorder 请求脚本）；仍使用原有方法和原有补充视角抓取流程。不得把历史候选 README/命令当成生产部署许可。\n'
        '- 后续承接本窗口的论文验证代码和资料继续在上述 alicia_ws_full 独立目录中保存，不修改或混入当前抓取源码、启动配置、门限和控制逻辑。\n'
        '- 用户本轮明确：仅迁移和说明，不启动/连接 ROS 或设备，不执行抓取。详情见独立目录 `TASK_SCOPE.md`、`PRODUCTION_EXCLUSION.md`、`relocation.json`。\n').encode('utf-8')
    if agents.read_bytes()!=old:raise RuntimeError('AGENTS changed concurrently')
    with agents.open('ab') as f:f.write(addition)
    updated=agents.read_bytes()
    if updated!=old+addition:raise RuntimeError('scope document concurrent change')
    (MIG/'active_project_scope_note.patch').write_text(''.join(difflib.unified_diff(old.decode().splitlines(True),updated.decode().splitlines(True),fromfile='a/AGENTS.md',tofile='b/AGENTS.md')),encoding='utf-8')
    write_json(MIG/'active_project_document_change.json',dict(path=str(agents),before_sha256=sha(old),after_sha256=sha(updated),
        only_policy_document_changed=True,no_executable_logic_changed=True))
    after_production=production_check(production_rows);write_json(MIG/'production_after.json',after_production)
    control=ACTIVE/'picture/rgbd_recorder_control'
    if control.exists():raise RuntimeError('unexpected research control directory exists; do not modify automatically')
    receipt=dict(status='relocated_and_research_scope_recorded',root=str(ROOT),moved=moved,
        moved_file_count=sum(r['files'] for r in moved),moved_bytes=sum(r['bytes'] for r in moved),
        original_manifests_before_after_verified=True,production_files_checked=len(after_production),production_source_sha_unchanged=True,
        current_project_executable_or_config_changes=0,active_project_document_changes=[str(agents)],
        research_control_directory_absent=True,formal_grasp_use_of_experimental_method='forbidden',
        formal_grasp_method='existing_original_supplementary_view_flow',conversation_scope='paper_innovation_feasibility_and_validation_only',
        user_clarification='only relocation and original-flow note; no device actions this round',
        actions=dict(ROS_connections_or_starts=0,device_operations=0,device_parameter_queries=0,new_captures=0,
            complete_network_calls=0,Stage2_calls=0,grasp_evaluation_calls=0,production_deployments=0,runtime_lock_changes=0),
        historical_sealed_contents_rewritten=0,symlinks_left_at_original_paths=0,
        elapsed_wall_sec=time.monotonic()-start,finished_utc=datetime.datetime.now(datetime.timezone.utc).isoformat())
    write_json(MIG/'RECEIPT.json',receipt)
    (ROOT/'README.md').write_text('''# 论文创新点研究验证：独立保存

**本窗口只负责论文创新点的研究可行性与验证。正式机械臂抓取不得使用这里保存的实验方法；正式任务继续使用原有补充视角抓取流程。**

- [任务范围](TASK_SCOPE.md)
- [正式抓取禁用说明](PRODUCTION_EXCLUSION.md)
- [原路径到现路径映射](relocation.json)
- [迁移核验回执](migration/RECEIPT.json)
- [迁移命令与日志](migration/commands_and_log.jsonl)
- [源文件原始身份与 SHA 清单](migration/inventory_before.json)
- `sources/`：已迁出的准备版与被动接线候选源码；两版封口保持。
- `run_records/`：两版对应的离线运行资料、日志、源码包、SHA、报告和模拟故障。

所有迁入文件按原字节保留；旧 README 和命令是历史记录，其原路径通过 relocation.json 查询。旧的生产接线/采集指令已被禁用说明覆盖，不得照搬执行。在用项目中不保留这些目录或指向它们的符号链接。只在在用项目 AGENTS.md 添加本窗口隔离要求，没有修改生产源码、配置或逻辑。

本轮只迁移和说明，没有操作设备或进行补充视角抓取。
''',encoding='utf-8')
    note('complete',files=receipt['moved_file_count'],bytes=receipt['moved_bytes'],production_35_sha_unchanged=True,device_operations=0)
    # New outer seal preserves the original inner seals and records every moved file.
    excluded={'SHA256SUMS','SHA256SUMS.sha256','SEALED.json'}
    paths=sorted(p for p in ROOT.rglob('*') if p.is_file() and str(p.relative_to(ROOT)) not in excluded)
    with (ROOT/'SHA256SUMS').open('x',encoding='utf-8') as f:
        for p in paths:f.write(sha(p.read_bytes())+'  '+str(p.relative_to(ROOT))+'\n')
    manifest_hash=sha((ROOT/'SHA256SUMS').read_bytes())
    (ROOT/'SHA256SUMS.sha256').write_text(manifest_hash+'  SHA256SUMS\n',encoding='utf-8')
    for line in (ROOT/'SHA256SUMS').read_text().splitlines():
        expected,rel=line.split('  ',1)
        if sha((ROOT/rel).read_bytes())!=expected:raise RuntimeError('outer readback mismatch: '+rel)
    write_json(ROOT/'SEALED.json',dict(status='sealed_relocation',manifest_sha256=manifest_hash,files_readback_verified=len(paths),
        moved_original_files_sha_preserved=receipt['moved_file_count'],production_source_sha_unchanged=True,
        formal_grasp_experimental_method_forbidden=True,conversation_scope='paper_innovation_validation',device_operations=0))
    print(json.dumps(dict(status='complete',root=str(ROOT),moved_files=receipt['moved_file_count'],
        sha_verified_files=len(paths),production_35_sha_unchanged=True,all_old_paths_absent=True),ensure_ascii=False))


if __name__=='__main__':main()
