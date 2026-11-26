"""Explicit source-sync push, then independent fresh remote readback."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0,str(W));sys.path.insert(0,str(W/'tools'))
from experiment_storage import select
from simulation_validation.evidence import checked_path,reference,write_new

C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
O=C.parent/'github_source_sync_20261114_r1615'
LOCAL=W/'.runtime/github_source_sync_20261114_r1615'
REPO=LOCAL/'repository.git';FRESH=LOCAL/'fresh_readback.git'
TARGET='https://github.com/keniggg/Robot-Controller-Source-20261112.git'
API='repos/keniggg/Robot-Controller-Source-20261112'
BASE='08ccc7bf9a35e47e2160f591876da32709a301f4'
TITLE='完整补充视角抓取任务完成（MuJoCo，至双侧受力闭合）'
ENV=dict(os.environ,GIT_TERMINAL_PROMPT='0',GIT_CONFIG_NOSYSTEM='1')
for key in ('GIT_DIR','GIT_WORK_TREE','GIT_COMMON_DIR','GIT_INDEX_FILE',
            'GIT_OBJECT_DIRECTORY','GIT_ALTERNATE_OBJECT_DIRECTORIES'):
    ENV.pop(key,None)


def run(argv,data=None,timeout=600):
    r=subprocess.run(argv,input=data,stdout=subprocess.PIPE,stderr=subprocess.PIPE,env=ENV,timeout=timeout)
    if r.returncode:
        raise RuntimeError('command failed: '+repr(argv[:4])+' '+r.stderr.decode(errors='replace')[:2000])
    return r.stdout


def git(repo,*args,data=None,timeout=600):
    return run(['git','--git-dir='+str(repo),*args],data=data,timeout=timeout)


def gh(*args):
    return run(['gh','api',*args],timeout=60)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('phase',choices=['push','verify'])
    parser.add_argument('--expected-preparation-sha256',required=True)
    parser.add_argument('--expected-commit',required=True)
    args=parser.parse_args()
    prep_path=O/'preparation.json'
    assert reference(prep_path)['sha256']==args.expected_preparation_sha256
    prep=json.loads(prep_path.read_bytes());commit=args.expected_commit
    assert prep['commit']==commit and prep['parent_commit']==BASE and prep['target']==TARGET
    assert not prep['credential_pattern_findings'] and not prep['source_modified'] and not prep['remote_uploaded']
    storage=select('ssd');binding=prep['storage_binding'];storage.validate(O,expected=binding)
    assert binding['filesystem_uuid']=='32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
    review=W/'.runtime/simulation_resume_r1017/staging_resume_r1578/github_sync_review/FINAL_REVIEW.json'
    assert reference(review)['sha256']=='dfeb34dd7a278517463afde7e037c50660e81646c510962d0c26e567b76c871e'
    assert checked_path(prep['helper'])==W/'.runtime/simulation_resume_r1017/prepare_github_source_sync_r1615.py'
    assert prep['helper']['sha256']=='f0fcaf14dacf807f75ae9989fe407f8cb92578067209bbf6a18cfa15282cabaf'
    assert git(REPO,'rev-parse','refs/heads/main').decode().strip()==commit
    assert git(REPO,'rev-parse',commit+'^{tree}').decode().strip()==prep['tree']
    assert git(REPO,'rev-list','--parents','-n','1',commit).decode().split()==[commit,BASE]
    assert git(REPO,'log','-1','--format=%s',commit).decode().strip()==TITLE
    manifest=checked_path(prep['source_manifest'])
    assert git(REPO,'show',commit+':SOURCE_MANIFEST.jsonl')==manifest.read_bytes()
    info=json.loads(gh(API))
    assert info['private'] is True and info['full_name']=='keniggg/Robot-Controller-Source-20261112'
    assert info['default_branch']=='main'
    remote=gh(API+'/git/ref/heads/main','--jq','.object.sha').decode().strip()
    if args.phase=='push':
        assert remote==BASE,'target branch moved; stop for fresh inspection, never force'
        assert not (O/'push_attempt.json').exists(),'push already attempted; inspect before any new mutation'
        write_new(O/'push_attempt.json',dict(schema=1,at_utc=datetime.now(timezone.utc).isoformat(),
            explicit_user_authorization=True,target=TARGET,branch='main',expected_remote_parent=BASE,
            commit=commit,preparation=reference(prep_path),force=False,helper=reference(__file__)))
        command=['git','--git-dir='+str(REPO),'-c','credential.helper=',
            '-c','credential.helper=!/usr/bin/gh auth git-credential','push',TARGET,
            'refs/heads/main:refs/heads/main']
        print('Pushing source snapshot by ordinary fast-forward; no force.',flush=True)
        failure=None;returncode=None;stdout=b'';stderr=b''
        try:
            r=subprocess.run(command,stdout=subprocess.PIPE,stderr=subprocess.PIPE,env=ENV,timeout=600)
            returncode=r.returncode;stdout=r.stdout;stderr=r.stderr
        except Exception as exc:
            failure=type(exc).__name__+': '+str(exc)
        storage.validate(O,expected=binding)
        (O/'push_stdout.log').write_bytes(stdout);(O/'push_stderr.log').write_bytes(stderr)
        after=gh(API+'/git/ref/heads/main','--jq','.object.sha').decode().strip()
        write_new(O/'push_result.json',dict(schema=1,at_utc=datetime.now(timezone.utc).isoformat(),
            returncode=returncode,transport_exception=failure,remote_after=after,commit=commit,
            target=TARGET,force=False,remote_contains_prepared_head=after==commit,
            stdout=reference(O/'push_stdout.log'),stderr=reference(O/'push_stderr.log'),
            original_project_push_performed=False,helper=reference(__file__)))
        assert after==commit,'remote commit not confirmed; no automatic repeat push'
        print(json.dumps(dict(pushed=True,commit=commit,readback_pending=True)),flush=True)
        return
    assert remote==commit and json.loads((O/'push_result.json').read_bytes())['remote_contains_prepared_head']
    assert not FRESH.exists() and not (O/'upload_verification.json').exists()
    run(['git','init','--bare',str(FRESH)])
    git(FRESH,'symbolic-ref','HEAD','refs/heads/main')
    assert not (FRESH/'objects/info/alternates').exists()
    git(FRESH,'config','gc.auto','0');git(FRESH,'config','pack.threads','2')
    print('Fetching independent remote readback (no local object alternates).',flush=True)
    git(FRESH,'-c','credential.helper=','-c','credential.helper=!/usr/bin/gh auth git-credential',
        'fetch','--no-tags',TARGET,'refs/heads/main:refs/heads/main')
    assert git(FRESH,'rev-parse','refs/heads/main').decode().strip()==commit
    assert git(FRESH,'rev-parse',commit+'^{tree}').decode().strip()==prep['tree']
    listing=git(FRESH,'ls-tree','-r','-z',commit)
    assert listing==git(REPO,'ls-tree','-r','-z',commit)
    remote_manifest=git(FRESH,'show',commit+':SOURCE_MANIFEST.jsonl')
    assert hashlib.sha256(remote_manifest).hexdigest()==prep['source_manifest']['sha256']
    rows=[json.loads(line) for line in remote_manifest.splitlines()]
    assert len(rows)==prep['source_files']
    by_path={r['path']:r for r in rows};assert len(by_path)==len(rows)
    expected={};paths=0;unmanaged=[]
    for entry in listing.split(b'\0'):
        if not entry:continue
        head,path=entry.split(b'\t',1);mode,kind,oid=head.split();path=os.fsdecode(path)
        assert kind==b'blob';mode=mode.decode();oid=oid.decode();paths+=1
        if path in by_path:
            row=by_path[path];assert (mode,oid)==(row['mode'],row['git_oid']);sha=row['sha256']
        elif path in prep['metadata_files']:
            row=prep['metadata_files'][path];assert (mode,oid)==('100644',row['git_oid']);sha=row['sha256']
        else:
            unmanaged.append(path);sha=hashlib.sha256(git(REPO,'cat-file','blob',oid)).hexdigest()
        if oid in expected:assert expected[oid]==sha
        expected[oid]=sha
    assert paths==prep['total_git_paths']
    print('Verifying source paths/modes and',len(expected),'unique remote blobs.',flush=True)
    proc=subprocess.Popen(['git','--git-dir='+str(FRESH),'cat-file','--batch'],
        stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,env=ENV)
    verified=0;verified_bytes=0
    try:
        for oid,sha in expected.items():
            proc.stdin.write((oid+'\n').encode());proc.stdin.flush()
            header=proc.stdout.readline().split()
            assert len(header)==3 and header[0].decode()==oid and header[1]==b'blob'
            remaining=int(header[2]);verified_bytes+=remaining;h=hashlib.sha256()
            while remaining:
                block=proc.stdout.read(min(1024**2,remaining));assert block
                h.update(block);remaining-=len(block)
            assert proc.stdout.read(1)==b'\n' and h.hexdigest()==sha
            verified+=1
            if verified%1000==0:print('Remote blobs verified:',verified,flush=True)
        proc.stdin.close();assert proc.wait(timeout=30)==0
    finally:
        if proc.poll() is None:proc.kill();proc.wait(timeout=10)
    fsck=git(FRESH,'fsck','--full','--no-reflogs')
    storage.validate(O,expected=binding)
    (O/'remote_fsck.txt').write_bytes(fsck)
    status=git(FRESH,'show',commit+':provenance/VALIDATION_STATUS.json')
    validation=json.loads(status)
    assert validation['accepted_milestone']['candidate_full_phase_passed'] is True
    assert validation['accepted_milestone']['original30_checks_passed'] is True
    assert validation['latest_full_task']['candidate_full_phase_passed'] is False
    assert validation['lift_tested'] is False and validation['hardware_acceptance'] is False
    receipt=dict(schema=1,completed_utc=datetime.now(timezone.utc).isoformat(),
        label=TITLE,repository='keniggg/Robot-Controller-Source-20261112',private=True,
        branch='main',commit=commit,parent=BASE,tree=prep['tree'],
        commit_url='https://github.com/keniggg/Robot-Controller-Source-20261112/commit/'+commit,
        source_files=len(rows),total_git_paths=paths,unique_blobs_sha256_read_back=verified,
        unique_blob_bytes_read_back=verified_bytes,all_remote_blobs_sha256_verified=True,
        all_remote_paths_modes_and_oids_match=True,source_manifest_sha256=hashlib.sha256(remote_manifest).hexdigest(),
        independently_fetched_without_alternates=True,git_fsck_passed=True,
        validation_summary=validation,unmanaged_existing_paths_preserved=unmanaged,
        source_only=True,installed_environment_uploaded=False,recordings_uploaded=False,
        original_project_push_performed=False,force_push=False,hardware_connected=False,lift_tested=False,
        preparation=reference(prep_path),push_result=reference(O/'push_result.json'),
        fsck=reference(O/'remote_fsck.txt'),helper=reference(__file__),storage_binding=binding)
    write_new(O/'upload_verification.json',receipt)
    (O/'PROGRESS.md').write_text('# GitHub源码同步完成\n\n'
        '备注：'+TITLE+'\n\n提交：'+receipt['commit_url']+'\n\n'
        '两棵真机/仿真源码树及候选补丁已同步，历史提交保留，原项目未推送。'
        '从远端独立读取的全部路径、模式、Git对象及唯一blob SHA256已核验。\n\n'
        '备注绑定已通过的1583/source1562补视至双侧受力闭合阶段；最新1599/source1592失败及未修复问题也已说明。'
        '抬升、真机、实时性能未验收；没有启动新物理或硬件任务。\n',encoding='utf-8')
    storage.validate(O,expected=binding)
    print(json.dumps(dict(verified=True,source_files=len(rows),total_git_paths=paths,
        unique_blobs=verified,commit=commit,url=receipt['commit_url'],
        receipt=reference(O/'upload_verification.json')),ensure_ascii=False),flush=True)


if __name__=='__main__':
    main()
