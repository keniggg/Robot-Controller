"""Compare fresh frozen CONTACT cumulative propagation with its sealed parent."""
import argparse
from collections import Counter
from pathlib import Path

from regression_inputs import digest, csv_rows, jsonl, json_obj, keyed, require
from score_mask_prop import write_json

REPLAY='predictions/causal/CONTACT__nominal'
TABLE='results/causal_replay_per_frame.csv'


def verify(root):
    ledger=json_obj(root/'audit/immutable_recovery_sources.json')
    parent=root.parent/ledger['baseline_version']
    for name,sha in ledger['baseline_result_hashes'].items():
        require(digest(parent/name)==sha,'Parent score/roster changed: '+name)
    previous=json_obj(parent/REPLAY/'causal_replay_receipt.json')
    run=json_obj(root/REPLAY/'causal_replay_receipt.json')
    current=root/REPLAY/'causal_rows.jsonl'
    require(run['status']==previous['status']=='PASS' and run['supervision_loaded'] is False,'Unsealed baseline')
    require(run['method_rows']==previous['method_rows']==2026 and run['exposures']==1013,'Malformed baseline roster')
    require(digest(current)==run['rows_sha256']==previous['rows_sha256'],'Canonical scientific rows changed')
    require(run['runtime']==previous['runtime'],'Frozen numerical environment changed')
    rows=list(jsonl(current))
    archive=keyed([r for r in csv_rows(parent/TABLE) if r['sequence']=='CONTACT'],('method','frame_id'))
    counts={m:Counter() for m in ('V1','V2')}
    bounds={m:[] for m in counts}
    for row in rows:
        m,f=row['method'],row['frame_id']
        published=archive[m,str(f)]
        mask=row['candidate_mask']
        require(mask['sha256']==published['new_mask_sha256']==digest(root/mask['path']),
                'Candidate SHA did not reconcile')
        require(row['q1_state']==published['new_q1_state'] and row['q2_state']==published['new_q2_state'],
                'Historical gate state did not reconcile')
        label=published['new_label']
        c=counts[m]
        c[label]+=1
        for g in ('q1','q2'):
            c[label+'_valid_'+g]+=row[g+'_state']=='VALID'
        if published['physical_contact_at_exposure']=='True':
            c['contact']+=1
            c['contact_good']+=label=='GOOD'
            bounds[m].append(float(published['new_iou']))
    for c in counts.values():
        require((c['GOOD'],c['BAD'],c['BAD_valid_q1'],c['BAD_valid_q2'],c['contact'],c['contact_good'])==
                (964,49,49,49,13,0),'Original MASK-PROP roster changed')
    return dict(status='PASS',baseline_version=parent.name,exposures=1013,method_rows=2026,
      candidate_hashes_read_back=2026,canonical_science_rows_sha256=run['rows_sha256'],
      independent_original_rgbd_replay=True,offline_wall_seconds=run['offline_clock_elapsed_s'],
      archived_source_delivery_times_equal=True,offline_clock_not_compared_with_online=True,
      source_and_diagnostic_states_and_float_bytes_equal=True,runtime=run['runtime'],
      methods={m:dict(**counts[m],contact_iou_range=[min(x),max(x)]) for m,x in bounds.items()})


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    root=p.parse_args().root.resolve(strict=True)
    r=verify(root)
    write_json(root/'results/baseline_reproduction.json',r)
    print(r['status'],r['methods'])
