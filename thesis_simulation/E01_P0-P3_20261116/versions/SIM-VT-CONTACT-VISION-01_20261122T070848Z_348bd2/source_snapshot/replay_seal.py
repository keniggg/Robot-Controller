"""Bind full paired offline predictions before opening supervision for evaluation."""
import argparse
from collections import Counter
import hashlib
import json
from itertools import zip_longest
from pathlib import Path


def digest(path):
    with path.open('rb') as f:
        h=hashlib.sha256()
        for b in iter(lambda:f.read(1048576),b''):
            h.update(b)
    return h.hexdigest()


def read_lines(path):
    with path.open() as f:
        for line in f:
            yield json.loads(line)


def seal(root):
    rule=root/'configs/active_schedule.json'
    parent=Path(json.loads(rule.read_bytes())['parent'])
    raw=parent/'raw/contact_attempt_001/vision'
    old=iter(read_lines(raw/'tracking_q1.jsonl'))
    c=Counter()
    diffs=Counter()
    input_refs={'frames.jsonl':digest(raw/'frames.jsonl'),'detections.jsonl':digest(raw/'detections.jsonl'),
                'tracking_q1.jsonl':digest(raw/'tracking_q1.jsonl')}
    a=root/'predictions/A.jsonl'
    b=root/'predictions/B.jsonl'
    for aa,bb in zip_longest(read_lines(a),read_lines(b)):
        assert aa['frame_uid']==bb['frame_uid']
        c['exposures']+=1
        c['A_anchors']+=aa['accepted_detector_anchor']
        c['B_anchors']+=bb['accepted_detector_anchor']
        c['B_extra']+=bb['extra_scheduled']
        for method in ('V1','V2'):
            original=next(old)
            assert original['method']==method and original['frame_uid']==aa['frame_uid']
            ma=aa['methods'][method]
            mb=bb['methods'][method]
            for key in ('tracker_valid','detector_valid','m3_update','m3_added_pixels','q1_state','q1_reason',
                        'q2_state','q2_reason','available_for_use','current_tracker_evidence','visual_valid',
                        'is_new_observation','evidence_kind','evidence_frame_id','evidence_source_time_s',
                        'visual_observation_age_s','visual_quality_status','visual_reject_reason'):
                if ma[key]!=original[key]:
                    diffs['A_vs_archive_'+key]+=1
                if ma[key]!=mb[key]:
                    diffs['A_vs_B_'+key]+=1
            for key,origkey in [('m0_sha256_npy','base_mask'),('m3_sha256_npy','m3_mask')]:
                if ma[key]!=(original[origkey] or {}).get('sha256'):
                    diffs['A_vs_archive_'+key]+=1
                if ma[key]!=mb[key]:
                    diffs['A_vs_B_'+key]+=1
            c['compared_method_frames']+=1
    assert next(old,None) is None and c['exposures']==1424 and c['compared_method_frames']==2848
    assert all(json.loads((root/'raw_replay'/branch/'receipt.json').read_bytes())['status']=='PASS' for branch in ('A','B'))
    groups=['predictions','anchor_events','quality_gates','region_recovery','tracking']
    files=[p for name in groups for p in (root/name).rglob('*') if p.is_file()]
    files.extend(root.rglob('raw_replay/[AB]/*.json*'))
    files.extend(root.rglob('raw_replay/[AB]/extra_detector_mask.npy'))
    files.extend([rule,root/'source_snapshot/replay_branch.py',Path(__file__)])
    inventory=root/'audit/replay_prediction_SHA256SUMS'
    with inventory.open('x',encoding='utf-8') as out:
        for p in sorted(set(files)):
            print(digest(p)+'  '+p.relative_to(root).as_posix(),file=out)
    result=dict(status='SEALED_BEFORE_NEW_INDEPENDENT_SCORING',inventoried_files=len(set(files)),
                sha256sums_sha256=digest(inventory),source_check_sha256=input_refs,counts=dict(c),differences=dict(diffs),
                archive_exact_agreement=not any(k.startswith('A_vs_archive_') for k in diffs),
                mask_comparison='bool numpy raster SHA256; one comparison per method and exposure',
                reference_for_parity='preexisting online branch only; no supervision opened',
                simulations=0,hardware_connections=0)
    with (root/'audit/replay_prediction_seal.json').open('x') as f:
        json.dump(result,f,indent=2)
    print(json.dumps(result))


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--root',type=Path,required=True)
    seal(p.parse_args().root.resolve(strict=True))
