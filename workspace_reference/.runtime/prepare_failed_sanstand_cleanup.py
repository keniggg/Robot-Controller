#!/usr/bin/env python3
"""Read-only external plan preparation for the user's one-time cleanup."""
import datetime as dt
import json
from pathlib import Path
import cleanup_failed_sanstand as cleanup

LOCAL = Path(__file__).resolve().parent


def bound_evidence(evidence):
    output = []
    seen = set()
    for item in evidence:
        p = Path(item.get('file', item.get('path', '')))
        cleanup.checked_path(p)
        if str(p) not in seen:
            output.append(dict(path=str(p), sha256=cleanup.digest(p)))
            seen.add(str(p))
    return output


def doc_excerpt(path, record_id):
    p = Path(path)
    lines = p.read_text(errors='replace').splitlines()
    matches = [i for i, line in enumerate(lines) if record_id in line]
    entries = []
    for i in matches[:3]:
        entries.append('文档第 %d 行附近：%s' % (i + 1, '\n'.join(lines[max(0, i-2):i+4])[:1000]))
    methods = [line for line in lines if any(word in line for word in ('修复', '改为', '修改', '回归', 'passed', '验收', '实物', '未通过')) and not line.startswith('#')]
    entries += ['相关问题族记录摘录：' + line[:300] for line in methods[:6]]
    return entries


def normalize_formal(row, doc_references):
    p = Path(row['path'])
    if row['outcome'] != 'failed' or not row['eligible_failure_bulk'] or row['success_conflict']:
        return None
    if row['state'] != 'complete' or row['recorder_closed'] is not True:
        return None
    manifest = json.loads((p / 'manifest.json').read_text())
    docs = doc_references.get(row['record_id'], [])
    full_docs = [cleanup.ROOT / doc for doc in docs]
    excerpts = []
    for doc in full_docs[:2]:
        if doc.is_file():
            excerpts.append('来源：' + str(doc) + '\n' + '\n'.join(doc_excerpt(doc, row['record_id'])))
    problem = (row.get('failure_reason') or row.get('planning_failure') or row['classification_reason'])[:1600]
    evidence = '\n'.join('- ' + e.get('excerpt', '')[:700] for e in row['evidence'][:4])
    solution = '\n\n'.join(excerpts) or '未找到直接对应本次记录的修复验收文档。后续思路：按原始失败原因重放失败阶段，核对源时间、坐标绑定、轨迹执行反馈和候选几何；修复后分别做回归与实机验收。此段是待验证思路。'
    command = manifest.get('metadata', {}).get('command', [])
    summary = ('# 实验简要记录\n\n实验：%s\n时间：%s\n\n'
               '## 发现的问题\n\n%s\n\n'
               '## 解决思路、方法与关联验证\n\n%s\n\n'
               '## 本次验证结果\n\n明确失败，未记为实物抓取成功。原自动结果：%s。\n%s\n\n'
               '记录方法/运行命令：%s\n\n'
               '关联文档中的后续修复、回归或子阶段通过，与本次失败结果分别保留，不代表本次任务通过。\n\n'
               '本次清理仅删除列入 user_cleanup_receipt.json 的原始录制文件，原结果、授权、文本日志、审计和恢复元数据保留。\n') % (
                   row['record_id'], row['started_at'], problem, solution, row['automated_outcome'], evidence,
                   json.dumps(command, ensure_ascii=False))
    return dict(path=str(p), started_at=row['started_at'], classification='failed', formal_record=True,
                evidence=row['evidence'], bound_evidence=bound_evidence(row['evidence']),
                delete_paths=[f['path'] for f in row['bulky_files']], summary_markdown=summary)


def normalize_legacy(row):
    p = Path(row['path'])
    if row['classification'] != 'verified_failed_standalone_legacy_experiment':
        return None
    evidence = row['failure_evidence']
    direct = '\n'.join('- %s:%s：%s' % (e['path'], e.get('line', ''), e['excerpt'][:700]) for e in evidence[:4])
    docs = []
    for d in row['linked_docs'][:2]:
        snippets = [s['text'][:900] for s in d.get('matching_sections', [])[:2]]
        docs.append('来源：' + d['path'] + '\n' + '\n'.join(snippets))
    summary = ('# 实验简要记录\n\n实验：%s\n时间：%s\n\n'
               '## 发现的问题\n\n%s\n\n%s\n\n'
               '## 解决思路和方法\n\n%s\n\n%s\n\n'
               '## 验证记录\n\n%s\n\n%s\n\n%s\n\n'
               '原始文本、JSON、配置和审计保留。原始录制的删除范围见 user_cleanup_receipt.json。\n') % (
                   row['record_id'], row['date'], row['problem'], direct, row['fix'], row['method'],
                   row['validation'], '\n\n'.join(docs), row['summary_scope_note'])
    return dict(path=str(p), started_at=row['date'] + 'T00:00:00+00:00', classification='failed', formal_record=False,
                evidence=evidence, bound_evidence=bound_evidence(evidence), delete_paths=[f['path'] for f in row['bulk_files']],
                summary_markdown=summary)


def main():
    formal = json.loads((LOCAL / 'storage_cleanup_classification.json').read_text())
    old = json.loads((LOCAL / 'storage_cleanup_old_ros.json').read_text())
    retention = json.loads((LOCAL / 'storage_cleanup_retention_review.json').read_text())
    records = []
    for row in old['candidates']:
        records.append(normalize_legacy(row))
    for row in formal['records']:
        records.append(normalize_formal(row, retention['documentation_references_by_record']))
    records = sorted((r for r in records if r is not None), key=lambda r: (r['started_at'], r['path']))
    selected = []
    estimate = cleanup.free_bytes()
    opened = cleanup.open_paths()
    for record in records:
        if estimate >= 50 * cleanup.GIB:
            break
        d = cleanup.checked_path(record['path'])
        deletion = []
        for path in record.pop('delete_paths'):
            p = cleanup.checked_path(path)
            if p.suffix.lower() not in cleanup.BULK:
                raise RuntimeError('not allowlisted raw: ' + str(p))
            if estimate >= 50 * cleanup.GIB:
                break
            f = dict(path=str(p), identity=cleanup.identity(p))
            deletion.append(f)
            estimate += f['identity']['allocated']
        if not deletion:
            continue
        deleting = set(f['path'] for f in deletion)
        record['delete_files'] = deletion
        record['keep_files'] = [dict(path=str(p), identity=cleanup.identity(p)) for p in sorted(d.rglob('*')) if p.is_file() and str(p) not in deleting]
        cleanup.validate_record(record, opened)
        selected.append(record)
    stamp = dt.datetime.now(dt.timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    plan = dict(schema=1, authorization='用户明确要求删除 SanStand 最早失败实验约50G原始记录，保留问题发现、解决思路/方法和验证记录，达到约50G空间即停止。',
                created_at=cleanup.now(), initial_available_bytes=cleanup.free_bytes(), target_available_bytes=50*cleanup.GIB,
                max_available_bytes=53*cleanup.GIB, mount_device=cleanup.MOUNT.stat().st_dev,
                external_run_path=str(cleanup.ROOT / 'maintenance' / ('user_failed_cleanup_' + stamp)),
                records=selected, protect_records=[r['path'] for r in formal['records'] if r['outcome'] != 'failed'],
                input_sha256={str(LOCAL/n):cleanup.digest(LOCAL/n) for n in ('storage_cleanup_classification.json','storage_cleanup_old_ros.json','storage_cleanup_retention_review.json')})
    path = LOCAL / 'storage_cleanup_plan.json'
    path.write_text(json.dumps(plan, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(dict(plan=str(path), sha256=cleanup.digest(path), records=len(selected),
                         raw_files=sum(len(r['delete_files']) for r in selected),
                         delete_allocated_gib=sum(f['identity']['allocated'] for r in selected for f in r['delete_files'])/cleanup.GIB,
                         estimated_available_gib=estimate/cleanup.GIB,
                         first=selected[0]['path'], last=selected[-1]['path']), ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
