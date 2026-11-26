"""Independently reconcile fresh CONTACT baseline output and the sealed original."""
import argparse
from collections import Counter
import json
from pathlib import Path

from regression_inputs import csv_rows, digest, json_obj, jsonl, keyed, require


def verify(root):
    origin = json_obj(root / 'audit/immutable_inputs.json')
    parent = root.parent / origin['quality03_version']
    tracker = json_obj(root / 'results/baseline/causal_replay_receipt.json')
    q2dir = root / 'results/regression_q2_decisions'
    q2 = json_obj(q2dir / 'q2_prediction_seal.json')
    for name, expected in origin['archived_score_inputs'].items():
        require(digest(parent / name) == expected, name)
    tracker_checksum = digest(root / 'results/baseline/causal_replay_rows.jsonl')
    require(tracker_checksum == tracker['outputs']['replayed_rows']['sha256'], 'New original tracker receipt mismatch')
    require(tracker['status'] == q2['status'] == 'PASS', 'Baseline algorithms reported discrepancy')
    require(tracker['exposures'] == 1013 and tracker['method_rows'] == 2026 == q2['scored_rows'], 'Baseline roster')
    previous = json_obj(parent / 'results/baseline/causal_replay_receipt.json')
    require(tracker['runtime'] == previous['runtime'], 'Frozen numerical runtime mismatch')
    require(tracker_checksum == origin['archived_score_inputs']['results/baseline/causal_replay_rows.jsonl'],
            'Canonical tracker rows differ')
    pred = q2dir / 'q2_decisions.jsonl'
    require(digest(pred) == q2['decisions_sha256'], 'Q2 hash')
    old = [r for r in jsonl(parent / 'results/regression_q2_decisions/q2_decisions.jsonl') if r['sequence'] == 'CONTACT']
    new = [r for r in jsonl(pred)]
    exact_count = sum(json.dumps(a,sort_keys=True,allow_nan=False) == json.dumps(b,sort_keys=True,allow_nan=False)
                      for a,b in zip(old,new))
    require(len(old) == len(new) == exact_count == 2026, 'Fresh original Q2 states or floating diagnostics differ')
    scored = [r for r in csv_rows(parent / 'results/regression_metrics/regression_exposure_results.csv')
              if r['sequence'] == 'CONTACT']
    scored = keyed(scored, ('method','frame_uid'))
    scores = {}
    for method in ('V1','V2'):
        out = Counter()
        for row in (x for x in new if x['method'] == method):
            ref = scored[method,row['frame_uid']]
            require(row['candidate_mask']['sha256'] == ref['candidate_sha256'], 'Q2 labels paired with wrong mask')
            iou = float(ref['iou'])
            category = 'good' if iou >= 0.50 else 'bad'
            out[category] += 1
            out[f'{category}_Q1_{row["q1_state"]}'] += 1
            out[f'{category}_Q2_{row["q2_state"]}'] += 1
            if ref['physical_contact_at_exposure'] == 'True':
                out['contact_exposures'] += 1
                out[f'contact_Q2_{row["q2_state"]}'] += 1
                out['contact_below_iou'] += int(category == 'bad')
        require((out['good'],out['bad'],out['good_Q1_VALID'],out['bad_Q1_VALID'],
                 out['good_Q2_VALID'],out['bad_Q2_VALID'],out['contact_exposures'],out['contact_below_iou']) ==
                (799,214,799,214,719,4,13,13), 'Baseline counts differ')
        scores[method] = dict(out)
    return dict(status='PASS', exposures=1013, method_rows=2026,
                comparison={'tracker_canonical_bytes_equal': True, 'tracker_raster_pairs_exact': tracker['counts']['raster_pairs_equal'],
                  'tracker_discrete_differences': 0, 'tracker_float_differences': 0, 'q2_exact_rows': exact_count},
                baseline_counts=scores, runtime=tracker['runtime'], offline_tracker_seconds=tracker['replay_wall_seconds'],
                offline_q2_seconds=q2['runtime_sec'], tracker_sha256=tracker_checksum,
                q2_decisions_sha256=q2['decisions_sha256'], original_scores_relative_to_versions=parent.name+'/results/regression_metrics/regression_exposure_results.csv',
                new_physical=0,new_inference=0,new_render=0,new_hardware=0)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', type=Path, required=True)
    root = p.parse_args().root.resolve(strict=True)
    result = verify(root)
    with (root / 'results/baseline_reproduction.json').open('x',encoding='utf-8') as f:
        json.dump(result,f,ensure_ascii=False,indent=2,allow_nan=False)
        f.write('\n')
    print(result['status'], result['comparison'])
