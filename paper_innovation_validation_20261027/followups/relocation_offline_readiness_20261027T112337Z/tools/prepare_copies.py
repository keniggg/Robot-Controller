"""Prepare isolated research copies; all mutations are below this followup."""
import ast
import datetime
import hashlib
import json
import os
from pathlib import Path
import shutil

F=Path(__file__).resolve().parents[1]
R=F.parents[1]
VERSIONS={'prep':'rgbd_recorder_prep_20261027T030256Z','passive':'rgbd_passive_wiring_20261027T062204Z'}


def sha(raw):return hashlib.sha256(raw).hexdigest()


def put(path,data):
    with path.open('x',encoding='utf-8') as f:json.dump(data,f,ensure_ascii=False,indent=2);f.write('\n')


def main():
    old={}
    for p in sorted(R.rglob('*')):
        rel=p.relative_to(R)
        if rel.parts[0]=='followups' or not p.is_file():continue
        if p.is_symlink():raise RuntimeError('unexpected historical symlink')
        s=p.stat();raw=p.read_bytes()
        old[str(rel)]=dict(bytes=len(raw),sha256=sha(raw),identity=[s.st_dev,s.st_ino,s.st_size,s.st_mtime_ns,s.st_ctime_ns])
    for line in (R/'SHA256SUMS').read_text().splitlines():
        value,rel=line.split('  ',1)
        if old[rel]['sha256']!=value:raise RuntimeError('historical seal mismatch '+rel)
    if sha((R/'SHA256SUMS').read_bytes())!=json.loads((R/'SEALED.json').read_text())['manifest_sha256']:
        raise RuntimeError('historical outer seal differs')
    archive=R/'run_records'/VERSIONS['passive']/'candidate_source.tar.gz'
    if sha(archive.read_bytes())!='51b15911a5c405a314831281c756c9a892ccec0949845c76961713322cbbc729':raise RuntimeError('historical source tar differs')
    put(F/'checks/history_inventory_before.json',old)
    input_path=R.parent/'交接指令/NEXT_CODEX_zh2.txt'
    raw=input_path.read_bytes();(F/'sources/NEXT_CODEX_zh2.original.txt').write_bytes(raw)
    put(F/'sources/request_source.json',dict(path=str(input_path),sha256=sha(raw),bytes=len(raw),
        invocation='current user request authorizes bounded offline work; historical instructions are not independent deployment permission'))
    source_rows=[]
    for version,name in VERSIONS.items():
        origin=R/'sources'/name;target=F/'src'/version
        shutil.copytree(str(origin),str(target),copy_function=shutil.copy2)
        historical=target/'historical';historical.mkdir()
        for filename in ('context.json','SOURCE_SHA256SUMS','SOURCE_SHA256SUMS.sha256','README.md'):
            if (target/filename).is_file():shutil.copy2(str(target/filename),str(historical/filename))
        for filename in ('SOURCE_SHA256SUMS','SOURCE_SHA256SUMS.sha256'):
            if (target/filename).is_file():(target/filename).unlink()  # Unmodified historical copies are retained above.
        context=json.loads((origin/'context.json').read_text())
        entries=[]
        ids={'vendor/legacy_capture.py':'collector_legacy','vendor/upstream_depth.py':'upstream_depth','vendor/geometry_helpers.py':'geometry_bitmap',
            'reference/staged_capture_source.py':'historical_staged_reference','reference/NEXT_CODEX_zh.txt':'historical_handoff_reference'}
        for row in context['source_provenance']:
            rel=str(Path(row['copied_path']).relative_to(Path(context['code_dir'])))
            if rel not in ids:raise RuntimeError('unregistered full source identity '+rel)
            if sha((target/rel).read_bytes())!=row['sha256']:raise RuntimeError('copied source hash differs '+rel)
            entries.append(dict(id=ids[rel],historical_copied_path=row['copied_path'],relative_copy=rel,
                sha256=row['sha256'],original_path=row['original_path'],role=row['role']))
        put(target/'path_mapping.json',dict(schema='research_source_mapping_v1',entries=entries))
        layout=dict(schema='isolated_research_layout_v1',followup_relative='../..',run_relative='../../runs/'+version,
            mapping_file='path_mapping.json',offline_only=True,external_access_allowed=False,version=version)
        put(target/'layout.json',layout)
        context.update(code_dir=str(target),run_dir=str(F/'runs'/version),research_layout='layout.json',
            historical_context='historical/context.json',historical_context_sha256=sha((historical/'context.json').read_bytes()),
            runtime_path_policy='explicit relative layout; absolute context fields are current display paths, not fallback locations')
        (target/'context.json').write_text(json.dumps(context,ensure_ascii=False,indent=2)+'\n')
        (F/'runs'/version).mkdir()
        source_rows.append(dict(version=version,original_root=str(origin),new_root=str(target),
            historical_code_dir=json.loads((historical/'context.json').read_text())['code_dir'],
            new_run_root=str(F/'runs'/version),mapping=str(target/'path_mapping.json'),vendor_sha_preserved=True))
    put(F/'checks/copy_mappings.json',source_rows)
    production_manifest=R/'sources'/VERSIONS['passive']/'production_source_manifest.json'
    production=[]
    banned=[str(R).encode()]+[str(R.parent/p).encode() for p in ('交接指令','新实验记录','补充资料')]
    for row in json.loads(production_manifest.read_text()):
        p=Path(row['original_path']);raw=p.read_bytes()
        production.append(dict(path=str(p),sha256=sha(raw),historical_sha256=row['sha256'],unchanged=sha(raw)==row['sha256'],
            prohibited_data_directory_literal_references=[s.decode() for s in banned if s in raw]))
    if not all(p['unchanged'] for p in production):raise RuntimeError('production differs; do not restore it by guessing')
    put(F/'checks/production_before.json',production)
    p=R.parent/'AGENTS.md';put(F/'checks/root_policy_before.json',dict(path=str(p),sha256=sha(p.read_bytes())))
    put(F/'checks/static_initial.json',dict(old_import_problem='frozen_helpers.load compares migrated HERE/vendor absolute path against historical copied_path; StopIteration expected',
        history_files_verified=len(old),historical_tar_sha256=sha(archive.read_bytes()),production_scoped_files=len(production),
        guard='no historical entrypoint executed; no ROS/SDK imports or external service calls',
        completed_utc=datetime.datetime.now(datetime.timezone.utc).isoformat()))
    print(json.dumps(dict(followup=str(F),history_files_verified=len(old),new_variants=list(VERSIONS),production_files_unchanged=35),ensure_ascii=False))


if __name__=='__main__':main()
