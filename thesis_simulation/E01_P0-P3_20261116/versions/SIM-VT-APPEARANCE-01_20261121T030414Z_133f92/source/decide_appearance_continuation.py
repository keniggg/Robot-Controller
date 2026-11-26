"""Bind the sole allowed on-trajectory branch to sealed D0 scoring and frozen mechanics."""
import argparse
import hashlib
import json
from pathlib import Path


def read(p):
    return json.loads(p.read_bytes())


def save(p,d):
    with p.open('x',encoding='utf-8') as f:
        json.dump(d,f,ensure_ascii=False,indent=2,allow_nan=False)
        f.write('\n')


def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as stream:
        for b in iter(lambda:stream.read(1024*1024),b''):
            h.update(b)
    return h.hexdigest()


def run(root):
    def ref(p):
        return {'path':p.relative_to(root).as_posix(),'sha256':sha(p)}

    def bind(d):
        p=(root/d['path']).resolve(strict=True)
        assert root in p.parents and sha(p)==d['sha256'], d['path']
        return p

    protocol_path=root/'configs/protocol.json'
    protocol=read(protocol_path)
    prediction=root/'diagnostics/prediction/prediction_receipt.json'
    scoring=root/'supervision/matrix/score_receipt.json'
    score=read(scoring)
    predicted=read(prediction)
    all_stages=[root/x/'isolation_result.json' for x in (
        'diagnostics/effective_render','diagnostics/prediction','supervision/matrix')]
    isolated=all(read(x)['passed'] and not any(read(x)[k] for k in
        ('source_changed','import_violations','boundary_attempts')) for x in all_stages)
    assert score['protocol_sha256']==predicted['protocol_sha256']==sha(protocol_path)
    assert score['prediction_receipt_sha256']==sha(prediction)
    assert score['new_mj_steps']==predicted['new_mj_steps']==score['ctrl_writes']==predicted['ctrl_writes']==0
    assert predicted['supervision_accessed'] is False and score['frozen_detector_calls']==0
    joined=[json.loads(line) for line in bind(score['scored_index']).read_bytes().splitlines()]
    ids=[x['cell_id'] for x in protocol['cells']]
    assert [x['cell_id'] for x in joined]==ids and len(ids)==score['cell_count']==predicted['cell_count']
    assert protocol['reference_cell']==score['reference_cell_id'] and protocol['reference_state']=='D0'
    reference,=(r for r in joined if r['cell_id']==protocol['reference_cell'])
    appearances={r['id']:r for r in protocol['conditions']}
    config=appearances[reference['condition_id']]['appearance_config']
    assert reference['rgba']==read(bind(config))['rgba']==[0,0,0,1]
    assert config['sha256']==reference['appearance_config_sha256']
    ledger=read(root/'audit/locked_inputs.json')
    for path,record in ledger.items():
        assert sha(root/path)==sha(Path(record['original']))==record['sha256'],path
    old=read(root/'evidence/pilot02/policy.json')
    for key in ('source_snapshot','model','reference_trajectory','native_admission',
                'source_hold_result','source_hold_acceptance','last_applied_reference',
                'model_assets','historical_fixture','settling_policy','carton_geometry_profile','vision_config'):
        data=old[key]
        if isinstance(data,list):
            for item in data:
                bind(item)
        else:
            bind(data)
    arch=read(root/'plans/native_admission.json')
    assert arch['status']=='PASS' and arch['checked_reference_count']==860
    assert reference['source_state']['sha256']==old['source_snapshot']['sha256']==arch['source_sha256']
    assert reference['model_sha256']==old['model']['sha256']==arch['model_sha256']
    assert old['reference_trajectory']['sha256']==arch['reference_sha256']==protocol['physical_protocol']['reference_trajectory_sha256']
    assert old['budget']['max_steps']==859 and old['budget']['dt_s']==.002
    same_rgbd=bool(score['baseline_all_reproduced'] and predicted['baseline_all_reproduced'])
    complete=isolated and predicted['status']=='MATRIX_PREDICTION_PASS' and score['status']=='MATRIX_SCORE_PASS'
    qualified=bool(reference['qualified_static_anchor'] and reference['detection_status']=='qualified_anchor'
                   and reference['mask_iou'] is not None and reference['mask_iou']>=protocol['static_iou_min'])
    assert qualified==bool(score['qualified_reference_cell']) or not complete
    allowed=complete and same_rgbd and qualified
    reason='D0_REFERENCE_ACCEPTED' if allowed else 'D0_REFERENCE_NO_QUALIFIED_ANCHOR' if complete and same_rgbd else 'MATRIX_OR_BASELINE_NOT_VERIFIED'
    gate=dict(status='APPEARANCE_STATIC_D0_REFERENCE_PASS' if allowed else 'APPEARANCE_STATIC_D0_REFERENCE_BLOCKED',
              reason=reason,state_id='D0',rgba=[0,0,0,1],
              cell_id=reference['cell_id'],qualified_anchor=qualified,
              baseline_reproduced=same_rgbd,matrix_complete=bool(complete),matrix_cells=ids,
              detected_status=reference['detection_status'],mask_iou=reference['mask_iou'],
              model_sha256=old['model']['sha256'],source_sha256=old['source_snapshot']['sha256'],
              reference_sha256=old['reference_trajectory']['sha256'],appearance_config_sha256=config['sha256'],
              physical_static_scope_unchanged=True,native_admission_sha256=old['native_admission']['sha256'],
              source_color_control_preserved=True,protocol=ref(protocol_path),
              static_prediction=ref(prediction),static_score=ref(scoring),
              stage_isolation=[ref(p) for p in all_stages],current_anchor_findings_use_as_run_seed=False,
              additional_path_planning=False,still_requires_fresh_formal_index_zero=True)
    gate_path=root/'configs/continuation_gate.json'
    save(gate_path,gate)
    if allowed:
        old.update(protocol='APPEARANCE_01_SAME_PROCESS',appearance_config=config,appearance_admission=ref(gate_path))
        save(root/'configs/observation_pilot_policy.json',old)
    else:
        save(root/'runs/not_run.json',dict(status='NOT_RUN',reason=reason,actual_physical_trials=0,
             new_mj_steps=0,ctrl_write_calls=0,formal_exposures=0,no_new_color_or_pose_search=True))
    print(json.dumps(gate,ensure_ascii=False,indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    run(p.parse_args().root.resolve())
