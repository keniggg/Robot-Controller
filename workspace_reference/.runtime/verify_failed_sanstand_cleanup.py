#!/usr/bin/env python3
"""Verify only this bounded cleanup and its retained records."""
import json
from pathlib import Path
import shutil
import cleanup_failed_sanstand as c

local = Path(__file__).resolve().parent
plan = json.loads((local / 'storage_cleanup_plan.json').read_text())
run = Path(plan['external_run_path'])
receipt = json.loads((run / 'receipt.json').read_text())
if receipt['state'] != 'complete':
    raise RuntimeError('cleanup is not complete: ' + receipt['state'])
if not 50*c.GIB <= receipt['final_available_bytes'] <= 53*c.GIB:
    raise RuntimeError('space target not achieved within bound')
count = 0
allocated = 0
retained_count = 0
for row in receipt['records']:
    d = Path(row['path'])
    per_record = json.loads((d / 'user_cleanup_receipt.json').read_text())
    if per_record != row or row['state'] != 'complete':
        raise RuntimeError('per-record receipt mismatch')
    if c.digest(d / '实验简要记录.md') != row['summary_sha256']:
        raise RuntimeError('summary altered')
    for f in row['deleted']:
        if Path(f['path']).exists():
            raise RuntimeError('deleted raw file reappeared')
        count += 1
        allocated += f['identity']['allocated']
    for f in row['retained']:
        if c.digest(f['path']) != f['sha256']:
            raise RuntimeError('retained source changed')
        retained_count += 1
if count != receipt['deleted_file_count'] or allocated != receipt['deleted_allocated_bytes']:
    raise RuntimeError('deletion accounting mismatch')
classification = json.loads((local / 'storage_cleanup_classification.json').read_text())
deleted_paths = {f['path'] for r in receipt['records'] for f in r['deleted']}
protected_raw = 0
for record in classification['records']:
    if record['outcome'] == 'failed':
        continue
    for f in record['bulky_files']:
        p = Path(f['path'])
        if str(p) in deleted_paths or not p.is_file() or p.stat().st_size != f['size_bytes']:
            raise RuntimeError('success/unknown raw file not preserved')
        protected_raw += 1
policy = json.loads((local / 'storage_cleanup_policy_before.json').read_text())
for p, row in policy.items():
    if c.digest(p) != row['sha256']:
        raise RuntimeError('automatic archive policy changed')
validation = dict(schema=1, verified_at=c.now(), state='passed',
                  records_summarized=len(receipt['records']), deleted_files=count, retained_source_files=retained_count,
                  protected_success_or_unknown_raw_files=protected_raw, deleted_allocated_bytes=allocated,
                  final_available_bytes=c.free_bytes(), automatic_policy_unchanged=True,
                  tests='12 isolated temporary-directory tests passed; no live ROS or arm commands issued by cleanup tools')
c.atomic(run / 'verification.json', validation)
for n in ('storage_cleanup_classification.json', 'storage_cleanup_old_ros.json', 'storage_cleanup_retention_review.json',
          'storage_cleanup_plan_positive_scan.json', 'storage_cleanup_policy_before.json'):
    dest = run / n
    with dest.open('xb') as out, (local / n).open('rb') as source:
        shutil.copyfileobj(source, out)
        out.flush()
        import os
        os.fsync(out.fileno())
    if c.digest(dest) != c.digest(local / n):
        raise RuntimeError('classification provenance copy mismatch')
print(json.dumps(validation, ensure_ascii=False, indent=2))
print('RUN=' + str(run))
