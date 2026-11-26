"""Prepare a source-only incremental Git snapshot; never push from this script."""
import concurrent.futures as futures
from datetime import datetime, timezone
import collections
import gzip
import hashlib
import json
import os
from pathlib import Path
import re
import stat
import subprocess
import sys
import time

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
R = Path('/home/zhuyupei/alicia_wa_full')
B = W/'.runtime/simulation_resume_r1017'
sys.path.insert(0, str(W))
from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.isolation import _storage
from simulation_validation.batch import resources

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
OLD = C.parent/'github_source_snapshot_20261112_r2'
O = C.parent/'github_source_sync_20261114_r1615'
LOCAL = W/'.runtime/github_source_sync_20261114_r1615'
REPO = LOCAL/'repository.git'
TARGET = 'https://github.com/keniggg/Robot-Controller-Source-20261112.git'
BASE = '08ccc7bf9a35e47e2160f591876da32709a301f4'
TITLE = '完整补充视角抓取任务完成（MuJoCo，至双侧受力闭合）'
CPUS = list(range(4, 12))
ENV = dict(os.environ, GIT_TERMINAL_PROMPT='0', GIT_CONFIG_NOSYSTEM='1')
TOPS = {'src','tools','docs','srv','deployment','simulation_validation','.runtime','calibration_results'}
SOURCE_EXT = set('.py .pyi .c .cc .cpp .cu .cuh .cxx .h .hh .hpp .hxx .inl .cmake .xml .xacro .urdf .srdf .scad .mjcf .launch .yaml .yml .json .toml .cfg .ini .conf .rviz .msg .srv .action .sh .bash .zsh .service .timer .socket .rules .patch .diff .in .perspective .config .ipynb .ps1 .bat .cmd .html .css .js .ts .vue .qml .ui .qrc .md .rst .txt .pro .sdf .stl .dae .obj .mtl .mesh .svg .ico .ttf .png .jpg .jpeg .gif .csv'.split())
RUNTIME_EXT = set('.py .pyi .c .cc .cpp .cu .cuh .cxx .h .hh .hpp .hxx .inl .cmake .xml .xacro .urdf .srdf .scad .mjcf .launch .yaml .yml .toml .cfg .ini .conf .rviz .msg .srv .action .sh .bash .zsh .service .timer .socket .rules .patch .diff .in .perspective .config .ipynb .ps1 .bat .cmd .html .css .js .ts .md .rst'.split())
SOURCE_NAMES = {'CMakeLists.txt','Makefile','Dockerfile','LICENSE','LICENSE.txt','COPYING','NOTICE','AGENTS.md','README','README.md','package.xml','.gitignore','.gitattributes','.catkin_workspace','.clang-format','.clang-tidy','setup.cfg','SOURCES.json','simulation_manifest.json','.gitkeep','poetry.lock'}
PRUNE = {'.git','__pycache__','pycache','.pytest_cache','.mypy_cache','.ruff_cache','.cache','site-packages','dist-packages','node_modules','.venv','venv','build','devel','CMakeFiles','catkin_generated'}
PATTERNS = [
    ('github_token', re.compile(rb'\bgh[opusr]_[A-Za-z0-9]{36,255}\b')),
    ('github_fine_grained_token', re.compile(rb'\bgithub_pat_[A-Za-z0-9_]{40,}\b')),
    ('aws_access_key_id', re.compile(rb'\b(?:AKIA|ASIA)[A-Z0-9]{16}\b')),
    ('openai_project_key', re.compile(rb'\bsk-proj-[A-Za-z0-9_-]{35,}\b')),
    ('private_key_pem', re.compile(rb'-----BEGIN (?:RSA |EC |OPENSSH )?PRIVATE KEY-----\r?\n[A-Za-z0-9+/=\r\n]{64,}-----END (?:RSA |EC |OPENSSH )?PRIVATE KEY-----')),
]
EXCLUDED = collections.Counter()
EXCLUDED_STREAM = None
STORAGE = None
BINDING = None


def run(argv, data=None, timeout=180):
    r = subprocess.run(argv, input=data, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
        env=ENV, timeout=timeout)
    if r.returncode:
        raise RuntimeError('command failed: '+repr(argv[:4])+' '+r.stderr.decode(errors='replace')[:2000])
    return r.stdout


def git(*args, data=None, timeout=180):
    return run(['git','--git-dir='+str(REPO), *args], data=data, timeout=timeout)


def exclude(path, reason, directory=False):
    EXCLUDED[reason] += 1
    EXCLUDED_STREAM.write(json.dumps(dict(source=str(path), reason=reason,
        directory=directory), ensure_ascii=False)+'\n')


def reason(parts, directory=False):
    if any(p in PRUNE or p.startswith(('build.bak','devel.bak'))
           or p.endswith(('.dist-info','.egg-info')) for p in parts):
        return 'generated_or_environment_or_git_metadata'
    if any(p=='install' and (i==0 or parts[i-1]!='real-arm') for i,p in enumerate(parts)):
        return 'generated_install'
    if any(p in {'r22_reference_cpp_build','r22_reference_cpp_devel',
            'github_core_export_20261016_unfinished','github_core_export_readback_20261016_unfinished'}
            or p.startswith('github_source_sync_') for p in parts):
        return 'generated_build_or_previous_export'
    if any(p in {'open3d_runtime','python_dependencies','mujoco-3.2.3','realsense-2.56.5'} for p in parts):
        return 'installed_environment'
    if len(parts)>=4 and parts[:3]==('simulation_validation','vendor','pyopengl_3_1_7') and parts[3]!='SOURCES.json':
        return 'installed_environment'
    if parts and parts[-1].lower() in {'access.json','credentials.json','token.json','.env','.env.local'}:
        return 'access_credentials_not_source'
    if parts[-1:] != ('.gitkeep',):
        for i,p in enumerate(parts):
            if p=='data' and i+1<len(parts) and parts[i+1] in {'grasp_records','tactile_records','calibration'}:
                if directory and i+2==len(parts):
                    return None
                return 'experiment_recordings_not_source'
    return None


def permitted(parts):
    p=Path(*parts);name=p.name;ext=p.suffix.lower()
    if parts[0] not in TOPS:
        return len(parts)==1 and (name in SOURCE_NAMES or name.startswith(('README','LICENSE','requirements'))
            or ext in {'.py','.sh','.md','.toml','.cmake','.yaml','.yml','.msg','.srv'})
    if parts[0]=='calibration_results':
        return ext=='.scad' or name.startswith('README')
    if parts[0]=='.runtime':
        return ext in RUNTIME_EXT or name in SOURCE_NAMES or name.startswith('requirements') \
            or name=='experiment_storage.json' or ('candidate_models' in parts and name=='staging_manifest.json') \
            or ext in {'.stl','.dae','.obj','.mtl','.ui','.qrc'}
    if ext in {'.png','.jpg','.jpeg','.gif','.csv'}:
        return parts[0] in ('src','docs','deployment') or any(x in parts for x in ('fixtures','assets','resources'))
    return ext in SOURCE_EXT or name in SOURCE_NAMES or name.startswith(('LICENSE','README','requirements')) \
        or (not ext and 'scripts' in parts)


def selected(root, prefix):
    for current, dirs, files in os.walk(root, topdown=True, followlinks=False):
        rel=Path(current).relative_to(root);parts=rel.parts
        for name in list(dirs):
            p=parts+(name,);src=Path(current)/name;why=reason(p, True)
            if len(p)==1 and name not in TOPS:
                why='outside_requested_code_scope'
            if why:
                dirs.remove(name);exclude(src,why,True)
            elif src.is_symlink():
                dirs.remove(name);files.append(name)
        for name in sorted(files):
            p=parts+(name,);src=root/Path(*p);why=reason(p)
            if why is None and not permitted(p):
                why='non_source_runtime_or_recording_or_binary'
            if why:
                exclude(src,why)
            else:
                yield src, str(Path(prefix)/Path(*p))


def identity(st):
    return st.st_dev, st.st_ino, st.st_size, st.st_mtime_ns, st.st_mode


def capture(item):
    src, target=item;before=src.lstat()
    if stat.S_ISLNK(before.st_mode):
        link=os.readlink(src);raw=os.fsencode(link);kind='symlink';mode='120000'
    else:
        if not stat.S_ISREG(before.st_mode) or before.st_size>=100*1024**2:
            raise ValueError('selected input is not a regular source below 100MiB: '+str(src))
        raw=src.read_bytes();kind='file';mode='100755' if before.st_mode&0o111 else '100644'
    if identity(before)!=identity(src.lstat()):
        raise ValueError('source changed during capture: '+str(src))
    digest=hashlib.sha256(raw).hexdigest()
    oid=hashlib.sha1(b'blob '+str(len(raw)).encode()+b'\0'+raw).hexdigest()
    row=dict(path=target, source=str(src), type=kind, sha256=digest,
        bytes=len(raw), mode=mode, git_oid=oid)
    if kind=='symlink':
        row['target']=link
    return row, identity(before), raw


def add_blob(raw):
    return git('hash-object','-w','--stdin',data=raw).decode().strip()


def main():
    global EXCLUDED_STREAM, STORAGE, BINDING
    start=time.monotonic()
    assert not LOCAL.exists()
    res=resources()
    assert set(CPUS)<=set(res['affinity']) and res['cpu_quota_us']=='-1'
    assert res['memory']['MemAvailable']>=4*1024**3
    os.sched_setaffinity(0,CPUS)
    storage,binding=_storage(O,'ssd')
    STORAGE,BINDING=storage,binding
    assert binding['filesystem_uuid']=='32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
    assert os.statvfs(O.parent).f_bavail*os.statvfs(O.parent).f_frsize>=20*1024**3
    assert json.loads((OLD/'upload_verification.json').read_bytes())['commit']==BASE
    assert json.loads((C/'runtime_review_r1589/results.json').read_bytes())['candidate_full_phase_passed'] is True
    assert json.loads((C/'runtime_review_r1600/results.json').read_bytes())['candidate_full_phase_passed'] is False
    assert json.loads((C/'prepare_order_component_r1608/results.json').read_bytes())['all_passed'] is True
    O.mkdir();LOCAL.mkdir()
    write_new(O/'criteria.json',dict(schema=1, user_request='按照我之前对你的要求，上传代码同步到指定GitHub仓库，并且要备注完整补充视角抓取任务完成',
        target=TARGET, expected_parent=BASE, branch='main', title=TITLE,
        source_only=True, source_layout={'code/protocol-v3-upgrade':str(W),'code/workspace-main':str(R)},
        scope_matches_previous=reference(OLD/'preparer.py'), exclusions='installed environment/build/devel/logs/recordings/model weights/access secrets',
        source_capture_workers=8, cpu_affinity=CPUS, resources=res, storage_binding=binding,
        credential_patterns=[k for k,_ in PATTERNS], symlinks_followed=False,
        original_project_git_modified=False, push_performed=False, helper=reference(__file__)))
    run(['git','init','--bare',str(REPO)])
    git('symbolic-ref','HEAD','refs/heads/main')
    (REPO/'objects/info/alternates').write_text(str(OLD/'remote_readback.git/objects')+'\n')
    git('config','gc.auto','0');git('config','pack.threads','2')
    print('Reading current target branch; no push.',flush=True)
    git('-c','credential.helper=','-c','credential.helper=!/usr/bin/gh auth git-credential',
        'fetch','--no-tags',TARGET,'refs/heads/main:refs/remotes/origin/main',timeout=300)
    assert git('rev-parse','refs/remotes/origin/main').decode().strip()==BASE
    parent_listing=git('ls-tree','-r','-z',BASE)
    previous={};path_previous={}
    for entry in parent_listing.split(b'\0'):
        if not entry:continue
        head,path=entry.split(b'\t',1);mode,kind,oid=head.split()
        assert kind==b'blob'
        path_previous[os.fsdecode(path)]=(mode.decode(),oid.decode())
    parent_manifest=git('show',BASE+':SOURCE_MANIFEST.jsonl')
    for line in parent_manifest.splitlines():
        row=json.loads(line);mode,oid=path_previous[row['path']]
        assert mode==row['mode']
        previous[row['sha256']]=oid
    rows=[];identities={};new_blobs=0;new_bytes=0;scanned=set();findings=[]
    counts=collections.Counter();entries={}
    with gzip.open(O/'excluded_paths.jsonl.gz','wt') as EXCLUDED_STREAM:
        inputs=(item for root,prefix in ((W,'code/protocol-v3-upgrade'),(R,'code/workspace-main')) for item in selected(root,prefix))
        with futures.ThreadPoolExecutor(max_workers=8) as pool:
            pending=collections.deque()
            for _ in range(16):
                try:pending.append(pool.submit(capture,next(inputs)))
                except StopIteration:break
            while pending:
                row,ident,raw=pending.popleft().result()
                sha=row['sha256'];oid=row['git_oid']
                if sha in previous:
                    assert previous[sha]==oid
                else:
                    if sha not in scanned:
                        scanned.add(sha)
                        for kind,pattern in PATTERNS:
                            if pattern.search(raw):
                                findings.append(dict(path=row['path'],kind=kind))
                    if findings:
                        write_new(O/'credential_pattern_findings.json',dict(findings=findings, values_disclosed=False))
                        raise ValueError('credential pattern detected; stopped before commit and upload')
                    assert add_blob(raw)==oid
                    previous[sha]=oid;new_blobs+=1;new_bytes+=len(raw)
                assert row['path'] not in entries
                entries[row['path']]=(row['mode'],oid);rows.append(row)
                identities[row['source']]=ident
                counts['/'.join(Path(row['path']).parts[:2])]+=1
                if len(rows)%20000==0:
                    print('Captured source files:',len(rows),'new unique blobs:',new_blobs,flush=True)
                try:pending.append(pool.submit(capture,next(inputs)))
                except StopIteration:pass
    assert not findings
    changed=[p for p,v in identities.items() if identity(Path(p).lstat())!=v]
    assert not changed,('source changed during collective capture',changed[:10])
    print('Source capture complete:',len(rows),'files. Building local snapshot.',flush=True)
    metadata={}
    def blob(path,raw):
        oid=add_blob(raw);entries[path]=('100644',oid)
        metadata[path]=dict(sha256=hashlib.sha256(raw).hexdigest(),git_oid=oid,bytes=len(raw))
    manifest=O/'SOURCE_MANIFEST.jsonl'
    with manifest.open('x') as stream:
        for row in rows:stream.write(json.dumps(row,ensure_ascii=False,sort_keys=True)+'\n')
    blob('SOURCE_MANIFEST.jsonl',manifest.read_bytes())
    accepted=json.loads((C/'source_manifest_r1562.json').read_bytes())
    current=json.loads((C/'source_manifest_r1592.json').read_bytes())
    assert reference(C/'source_manifest_r1592.json')['sha256']=='7419fbf38de0879b422c1f6624590b75e280691908356b497d7c211db969b77b'
    captured_sha={r['source']:r['sha256'] for r in rows}
    canonical_overlap={p:h for p,h in current['canonical_source_sha256'].items() if p in captured_sha}
    assert canonical_overlap and all(captured_sha[p]==h for p,h in canonical_overlap.items()), 'captured canonical code differs from source1592'
    canonical_omitted=[]
    for path,digest in current['canonical_source_sha256'].items():
        if path in captured_sha:continue
        p=Path(path)
        if W in p.parents:
            parts=p.relative_to(W).parts
            why=reason(parts) or ('outside_requested_code_scope' if parts[0] not in TOPS else 'non_source_runtime_or_recording_or_binary')
        else:why='outside_exported_workspace_roots'
        canonical_omitted.append(dict(path=path,sha256=digest,reason=why))
    override=C/'support_diagnostic_plan_r1592/before/planning_diagnostics.py'
    override_target='provenance/accepted_completion_r1562/source_overrides/simulation_validation/planning_diagnostics.py'
    assert reference(override)['sha256']==accepted['canonical_source_sha256'][str(W/'simulation_validation/planning_diagnostics.py')]
    deltas=[p for p,h in accepted['canonical_source_sha256'].items() if current['canonical_source_sha256'].get(p)!=h]
    assert deltas==[str(W/'simulation_validation/planning_diagnostics.py')]
    blob(override_target,override.read_bytes())
    blob('provenance/accepted_completion_r1562/source_manifest.json',(C/'source_manifest_r1562.json').read_bytes())
    for filename in ('source_manifest_r1592.json',):
        blob('provenance/'+filename,(C/filename).read_bytes())
    success=json.loads((C/'runtime_review_r1589/results.json').read_bytes())
    failed=json.loads((C/'runtime_review_r1600/results.json').read_bytes())
    validation=dict(schema=1, label=TITLE,
        completed_scope='MuJoCo physical supplemental view, re-perception, re-planning, approach and bilateral loaded closure; stops before lift',
        accepted_milestone=dict(task=1583,review=1589,source=1562,
            review_ref=reference(C/'runtime_review_r1589/results.json'),
            source_ref=reference(C/'source_manifest_r1562.json'),
            original30_checks_passed=success['original30_checks_passed'],
            candidate_full_phase_passed=success['candidate_full_phase_passed'],
            all32_evidence_checks_passed=success['all32_evidence_checks_passed'],
            observer_records_dropped=30, physical_steps=success['physical_steps'],
            simulation_time_sec=success['simulation_time_sec'],physics_wall_sec=success['physics_wall_sec']),
        latest_full_task=dict(task=1599,review=1600,source=1592,
            candidate_full_phase_passed=failed['candidate_full_phase_passed'],
            reason='REFERENCE_PREPARE_NOT_STATIONARY; pending_complete=false before action4',
            closure_completed=False, completed_motion_actions=3, physical_steps=failed['physical_steps'],
            review_ref=reference(C/'runtime_review_r1600/results.json')),
        latest_component=dict(component=1608,executed=16,all_passed=True,
            meaning='Original endpoint ordering mechanism verified on constructed input; no new repair applied',
            result_ref=reference(C/'prepare_order_component_r1608/results.json')),
        accepted_source_override=override_target,
        current_added_simulation_file='simulation_validation/support_diagnostic_codec.py',
        portable_fixes=dict(mapped_geometry_only=True,rgb_valid_none=True,production_applied=False),
        full_autonomous_grasp_success=False,hardware_acceptance=False,real_time_performance_accepted=False,
        lift_tested=False,lift_success=None)
    blob('provenance/VALIDATION_STATUS.json',(json.dumps(validation,ensure_ascii=False,indent=2)+'\n').encode())
    docs=(B/'staging_resume_r1578/github_sync_review/RELEASE_NOTES_DRAFT.md').read_bytes()
    blob('VALIDATION_STATUS.md',docs)
    portable=(C/'production_transfer_status_r1610/STATUS.md').read_text().replace(
        '相关来源、补丁与实际调用记录由相邻 REFS.json 引用。',
        '可迁移补丁在 code/protocol-v3-upgrade/.runtime/simulation_resume_r1017 内；验证摘要见 provenance/VALIDATION_STATUS.json。')
    blob('provenance/PORTABLE_FIXES.md',portable.encode())
    summary=dict(schema=2,label=TITLE,prior_label='2026.11.12仿真模拟',sync_client_date='2026-11-14',
        captured_at_utc=datetime.now(timezone.utc).isoformat(),target=TARGET,parent_commit=BASE,
        scope='simulation source plus original real-robot grasp experiment source; excludes installed environment, build output, logs, recordings and model weights',
        sources={str(W):'code/protocol-v3-upgrade',str(R):'code/workspace-main'},
        source_files=len(rows),source_logical_bytes=sum(r['bytes'] for r in rows),counts=dict(counts),
        new_unique_source_blobs=new_blobs,new_source_blob_bytes=new_bytes,
        excluded_by_reason=dict(EXCLUDED),source_capture_workers=8,symlinks_followed=False,
        all_source_identities_stable_at_collective_capture=True,
        canonical_sources_captured_and_sha_verified=len(canonical_overlap),
        canonical_sources_omitted_by_source_only_policy=canonical_omitted,
        canonical_map_not_claimed_fully_exported=bool(canonical_omitted),
        milestone_code_source=1562,current_code_source=1592,
        full_autonomous_grasp_success=False,hardware_acceptance=False,real_time_performance_accepted=False,lift_tested=False)
    blob('SNAPSHOT_INFO.json',(json.dumps(summary,ensure_ascii=False,indent=2)+'\n').encode())
    readme='''# 完整补充视角抓取任务完成（MuJoCo，至双侧受力闭合）

2026.11.12仿真模拟的源码增量同步，2026-11-14。

已完成的阶段是补视、再感知、重规划、接近和双侧受力闭合，依据1583任务／1589审核／来源1562。原30项物理检查通过；取证全集仍有30条丢弃，不能宣称全部32项通过。未测试抬升，真机和实时性能尚未验收。

当前代码来源1592包含后续诊断记录优化；最新1599任务在预抓取准备处失败，交接问题尚未修复。它不能与已通过的1562里程碑混为一谈。原服务16项顺序组件已确认该窗口，但不是第三项已完成修复。

- `code/protocol-v3-upgrade/`：当前工作树的真机抓取业务源码、仿真代码、测试和必要模型／配置资源，含隔离候选源码。
- `code/workspace-main/`：外层原项目的真机抓取实验源码，保持独立目录。
- [验证说明](VALIDATION_STATUS.md)及[机器可读状态](provenance/VALIDATION_STATUS.json)：完成范围、原检查、最新失败及未完成项。
- [可迁移业务修复](provenance/PORTABLE_FIXES.md)：两项修复的范围和验证结论，未部署生产。
- `provenance/accepted_completion_r1562/`：已通过里程碑的原始来源绑定，以及相对当前代码唯一不同的诊断源码原件；新增诊断codec不是1562来源的一部分。
- `SOURCE_MANIFEST.jsonl`：所有同步源码的原路径、SHA256、Git对象、文件模式及符号链接目标。

安装环境、构建产物、日志、实验录制、模型权重及访问凭据不在同步范围。代码中的本地路径和环境绑定保持原样；本仓库是源码快照，运行依赖按文档在本地准备。仓库历史保留；本次不向原 `Robot-Controller` 项目写入，也不执行硬件部署。
'''
    blob('README.md',readme.encode())
    for path,item in path_previous.items():
        if not path.startswith(('code/protocol-v3-upgrade/','code/workspace-main/')) and path not in entries:
            entries[path]=item
    git('read-tree','--empty')
    index=b''.join(mode.encode()+b' '+oid.encode()+b'\t'+os.fsencode(path)+b'\0'
        for path,(mode,oid) in sorted(entries.items()))
    git('update-index','-z','--index-info',data=index)
    tree=git('write-tree').decode().strip()
    message=TITLE+'\n\n2026.11.12仿真模拟：同步真机抓取与仿真源码。\n\n已通过1583/source1562补视至双侧受力闭合阶段；抬升、真机和实时性能未验收。\n当前source1592最新1599在PREPARE交接失败，1608组件仅验证机制，未应用新修复。\n原仓库和历史提交保留，排除环境、构建、日志、录制、模型权重和凭据。\n'
    (O/'COMMIT_MESSAGE.txt').write_text(message)
    name=run(['git','-C',str(W),'config','user.name']).decode().strip()
    email=run(['git','-C',str(W),'config','user.email']).decode().strip()
    assert name and email
    commit=git('-c','user.name='+name,'-c','user.email='+email,'commit-tree',tree,'-p',BASE,data=message.encode()).decode().strip()
    git('update-ref','refs/heads/main',commit)
    listing=git('ls-tree','-r','-z',commit)
    actual={}
    for entry in listing.split(b'\0'):
        if not entry:continue
        head,path=entry.split(b'\t',1);mode,kind,oid=head.split();assert kind==b'blob'
        actual[os.fsdecode(path)]=(mode.decode(),oid.decode())
    assert actual==entries
    changed=[p for p,v in identities.items() if identity(Path(p).lstat())!=v]
    assert not changed,('source changed while building local commit',changed[:10])
    changes=git('diff-tree','--no-commit-id','--name-status','-r',BASE,commit).decode()
    (O/'CHANGES.txt').write_text(changes)
    write_new(O/'preparation.json',dict(summary,storage_binding=binding,
        commit=commit,tree=tree,total_git_paths=len(entries),metadata_files=metadata,
        source_manifest=reference(manifest),credential_pattern_findings=findings,
        historical_identical_blobs_reused=True,logical_source_checkout_not_created=True,
        original_project_git_modified=False,source_modified=False,
        repository=str(REPO),wall_sec=time.monotonic()-start,remote_uploaded=False,
        changed_path_count=len(changes.splitlines()),helper=reference(__file__)))
    (O/'preparer.py').write_bytes(Path(__file__).read_bytes())
    storage.validate(O,expected=binding)
    print(json.dumps(dict(prepared=True,commit=commit,tree=tree,files=len(entries),source_files=len(rows),
        changed_paths=len(changes.splitlines()),new_unique_source_blobs=new_blobs,
        new_source_blob_MiB=new_bytes/1024**2,wall_sec=time.monotonic()-start,
        output=str(O),remote_uploaded=False),ensure_ascii=False),flush=True)


if __name__=='__main__':
    try:
        main()
    except BaseException as exc:
        if STORAGE is not None and O.exists():
            STORAGE.validate(O,expected=BINDING)
            if not (O/'failure.json').exists():
                write_new(O/'failure.json',dict(at_utc=datetime.now(timezone.utc).isoformat(),
                    error_type=type(exc).__name__,error=str(exc)[:2000],
                    remote_uploaded=False,automatic_retry=False,helper=reference(__file__)))
        raise
