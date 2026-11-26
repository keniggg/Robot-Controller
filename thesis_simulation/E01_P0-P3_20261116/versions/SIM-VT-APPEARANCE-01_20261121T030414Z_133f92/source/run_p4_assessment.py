"""Reconcile sealed observations and score them using independent offline supervision."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
RAW=ROOT/'raw/physical'
VISION=RAW/'vision'
WORKER=RAW/'observation_result.json'
TRACE=RAW/'trajectory.jsonl'
RECON=ROOT/'supervision/p4_reconcile'
EVAL=ROOT/'supervision/p4_evaluate'
METRICS=ROOT/'results/p4_tracking'
EVALUATOR=ROOT/'source/audit_appearance_observation.py'
SCORER=ROOT/'source/score_appearance_tracking_archive.py'
CONFIG=ROOT/'configs/observation_vision.json'
ADAPTER=ROOT/'source/worktree/simulation_validation/observation_pilot_vision.py'
MODEL=ROOT/'models/frozen_scene/model.xml'


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def digest(path):
    state=hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda:stream.read(1<<20),b''):
            state.update(chunk)
    return state.hexdigest()


def read(path):
    return json.loads(path.read_bytes())


def rows(path):
    return [json.loads(line) for line in path.read_bytes().splitlines()]


def pin(base, ref):
    result=(base/ref['path']).resolve(strict=True)
    require(base.resolve() in result.parents and digest(result)==ref['sha256'], f'ARCHIVE_PIN_MISMATCH:{result}')
    return result


def seal(path):
    obj=read(path)
    require(obj['sandbox']['private_namespace_verified'] and obj['imported_source_audits'] and
            not any(obj[k] for k in ('source_changed','import_violations','boundary_attempts')),
            f'ISOLATION_RECEIPT_NOT_VERIFIED:{path}')
    return obj


def assessment(stage):
    raw_seal=RAW/'isolation_result.json'
    seal(raw_seal)
    result=read(WORKER)
    require(result['new_mj_steps']>0 and result['complete_visual_capture_calls']>0,
            'SEALED_PHYSICAL_RUN_HAS_NO_COMPLETED_VISUAL_CAPTURE')
    frames_path=VISION/'frames.jsonl'
    detections_path=VISION/'detections.jsonl'
    tracks_path=VISION/'tracking_q1.jsonl'
    frames=rows(frames_path)
    detections=rows(detections_path)
    tracks=rows(tracks_path)
    pins={raw_seal,WORKER,frames_path,detections_path,tracks_path}
    frozen_complete=[frame for frame in frames if frame['consumer_completed'] is True]
    require(len(frozen_complete)==result['complete_visual_capture_calls'],'PHYSICAL_RECEIPT_EXPOSURE_COUNT')
    if stage=='tracking':
        pins.add(EVAL/'isolation_result.json');seal(EVAL/'isolation_result.json')
        summary=EVAL/'supervision_summary.json';pins.add(summary)
        index=EVAL/'supervision/frames.jsonl';pins.add(index)
        gate=pin(RAW,result['runtime_anchor_gate']);pins.add(gate)
        for row in rows(index):
            pins.add(pin(EVAL,row['visible_mask']))
        command=[SCORER,'--online',VISION,'--supervision-index',index,'--worker-result',WORKER,'--output',METRICS]
        return METRICS,command,pins
    for f in frozen_complete:
        fields=['rgb','depth','support','capture_state'] if stage=='evaluate' else ['rgb','depth','support']
        for key in fields:
            pins.add(pin(VISION,{'path':f[key+'_path'],'sha256':f[key+'_sha256']}))
    for row,fields in [(r,('mask',)) for r in detections]+[(r,('mask','rejected_proposal','outside_support')) for r in tracks]:
        if row['frame_id']>=len(frozen_complete):
            continue
        for key in (fields if stage=='reconcile' else ('mask',)):
            if row[key] is not None:
                pins.add(pin(VISION,row[key]))
    command=[EVALUATOR,stage,'--adapter',ADAPTER,'--config',CONFIG,'--model',MODEL,'--online',VISION]
    if stage=='reconcile':
        command.extend(('--worker-result',WORKER));return RECON,command,pins
    policy_path=ROOT/'configs/observation_pilot_policy.json'
    policy=read(policy_path)
    pins.add(policy_path)
    appearance=pin(ROOT,policy['appearance_config'])
    decision_seal=RECON/'offline_reconciliation.json'
    trace=pin(RAW,result['trajectory']);require(trace==TRACE,'PHYSICAL_TRACE_NAME_MISMATCH')
    reconcile_seal=RECON/'isolation_result.json';seal(reconcile_seal)
    pins.update((trace,decision_seal,reconcile_seal,appearance))
    command.extend(('--trace',trace,'--seal',decision_seal,'--appearance-config',appearance))
    return EVAL,command,pins


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('stage',choices=('reconcile','evaluate','tracking'))
    options=cli.parse_args()
    output,child,pins=assessment(options.stage)
    cpus=','.join(map(str,sorted(os.sched_getaffinity(0))[:4]))
    launcher=[sys.executable,'-B',str(ROOT/'source/launch_appearance_stage.py'),'p4_'+options.stage,
              '--out',str(output),'--timeout','120','--cpus',cpus]
    for path in sorted(pins):
        launcher.extend(('--pin',str(path)))
    suffix=['--',*map(str,child)]
    for mode in ('plan','run'):
        rc=subprocess.run([*launcher,'--mode',mode,*suffix],check=False).returncode
        if rc:
            raise SystemExit(rc)
    require(seal(output/'isolation_result.json')['returncode']==0,f'ASSESSMENT_STAGE_FAILED:{options.stage}')


if __name__=='__main__':
    main()
