"""Read back the Q03 scientific tables using Python standard library only."""
import argparse
from collections import Counter, defaultdict
import csv
import hashlib
import json
import math
from pathlib import Path


def sha(path):
    digest=hashlib.sha256()
    with path.open('rb') as s:
        for block in iter(lambda:s.read(1048576),b''):
            digest.update(block)
    return digest.hexdigest()


def text(path):
    return json.loads(path.read_bytes())


def csvrows(path):
    with path.open('r',encoding='utf-8-sig',newline='') as stream:
        return list(csv.DictReader(stream))


def check(root, mode):
    manifest=text(root/'audit/release_readback_inputs.json')
    for name in ('baseline','candidate_config','candidate_source','paired_scores','policy_metrics'):
        ref=manifest[name]
        file=(root/ref['path']).resolve(strict=True)
        assert root in file.parents and sha(file)==ref['sha256'],name
    for ref in manifest['frozen_visual']:
        assert sha(root/ref['path'])==ref['sha256']
    co=text(root/manifest['baseline']['path'])
    selected=csvrows(root/manifest['paired_scores']['path'])
    expected=csvrows(root/manifest['policy_metrics']['path'])
    counts=defaultdict(Counter)
    policies=manifest['policy_columns']
    keys=manifest['group_columns']
    iou_key=manifest['iou_column']
    for row in selected:
        iou=None if row[iou_key] in ('','None','null') else float(row[iou_key])
        category='missing' if iou is None else 'good' if iou>=.5 else 'bad'
        if iou is not None:
            assert math.isfinite(iou) and 0<=iou<=1
        prefix=tuple(row[c] for c in keys)
        for policy,column in policies.items():
            t=row[column].upper()
            state='accept' if t in ('VALID','ACCEPTED','ACCEPT') else 'reject' if t in ('REJECTED','REJECT') else 'unknown'
            counts[prefix+(policy,)][(state,category)]+=1
    summaries=[]
    for row in expected:
        prefix=tuple(row[c] for c in manifest['metric_group_columns'])
        policy=row[manifest['policy_name_column']]
        if policy not in policies:
            continue
        found=counts[prefix+(policy,)]
        assert found, (prefix,policy)
        total_good=sum(v for (_,label),v in found.items() if label=='good')
        total_bad=sum(v for (_,label),v in found.items() if label=='bad')
        compare={'good':total_good,'bad':total_bad,'good_accept':found[('accept','good')],
                 'bad_accept':found[('accept','bad')]}
        for logical,val in compare.items():
            column=manifest['metric_columns'][logical]
            assert val==int(row[column]),(prefix,policy,column,val,row[column])
        summaries.append(dict(zip((*keys,'policy'),(*prefix,policy)),good=total_good,bad=total_bad,
                              good_accept=found[('accept','good')],bad_accept=found[('accept','bad')]))
    assert len(summaries)==len(counts)
    final=text(root/'results/acceptance.json')
    assert final['physical_trials_added']==final['mujoco_steps_added']==final['new_yolo_calls']==0
    assert final['new_render_calls']==final['hardware_connections']==0 and final['formal_m0_m6']=='HOLD'
    if mode=='full':
        fig=root/'figures/figure_manifest.json'
        assert fig.is_file()
        assert text(fig)['figure_count']==3
    if mode=='chat':
        lineage=csvrows(root/'来源对应表.csv')
        assert all(sha(root/r['local_path'])==r['full_content_sha256'] for r in lineage)
    return dict(status='READBACK_PASS',mode=mode,method='recounted all rows without sensor data, inference or rendering',
        scored_method_rows=len(selected),metric_rows=len(summaries),
        scored_counts=summaries,baseline_receipt_sha256=manifest['baseline']['sha256'],
        baseline_receipt_status=co.get('status'),candidate_source_sha256=manifest['candidate_source']['sha256'],
        logical_source_scope='analysis reports; raw replay requires the separately identified parent archives')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--mode',choices=('full','chat'),required=True)
    a=p.parse_args()
    print(json.dumps(check(a.root.resolve(strict=True),a.mode),ensure_ascii=False,indent=2))
