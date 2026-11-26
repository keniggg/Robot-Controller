"""Assemble read-only archived run statistics, acceptance and figure lineage."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path


def load(p):
    return json.loads(p.read_bytes())


def optional(p):
    return load(p) if p.is_file() else None


def rows(p):
    return [json.loads(line) for line in p.read_bytes().splitlines()] if p.is_file() else []


def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''):
            h.update(block)
    return h.hexdigest()


def pretty(p,d):
    with p.open('x',encoding='utf-8') as f:
        f.write(json.dumps(d,ensure_ascii=False,indent=2,allow_nan=False)+'\n')


def final(root):
    def ref(p):
        f=root/p
        return dict(path=str(p),sha256=sha(f),bytes=f.stat().st_size)

    preview=optional(root/'raw/preview/vision/vision_summary.json')
    native=optional(root/'plans/native_admission.json')
    preflight=optional(root/'raw/preflight/observation_preflight.json')
    physical=optional(root/'raw/physical/observation_result.json')
    online=optional(root/'raw/physical/vision/vision_summary.json')
    readback=optional(root/'results/archive_orchestration_audit.json')
    offline=optional(root/'results/offline_reconciliation.json')
    st=load(root/'evidence/observed_start.json')
    trace=rows(root/'raw/physical/trajectory.jsonl')
    figures=optional(root/'figures/plot_manifest.json') or []
    shots=(optional(root/'screenshots/manifest.json') or {}).get('images',[])
    physical_steps=int((physical or {}).get('real_mj_step_calls',0))
    attempts=int((root/'runs/one_observation_launch.json').is_file())
    static_tests_status=(root/'tests/observation_worker_unittest.log').is_file()
    run_id=(physical or preflight or {}).get('run_id')
    figure_manifest=dict(schema=1,plots=figures,screenshots=shots,source_model_sha256=st['model_sha256'])
    def ensure(art):
        a=ref(art['path'])
        if a['sha256']!=art['sha256']:
            raise ValueError('Artifact differs from figure manifest '+str(art['path']))
        return a

    acquisitions=rows(root/'raw/physical/vision/frames.jsonl')
    stat={
        'STATE_AND_REFERENCE_HANDOFF': dict(status=('PASS' if physical and physical['first_command_matches_last_applied']
                else 'PARTIAL' if preflight else 'BLOCKED'),
            planned_ref0_continuity=bool(preflight and preflight['ref0_bit_exact']),
            full_integration_state_readback=bool(preflight and preflight['recovered_full_state_bit_exact']),
            all_finger_references_preserved_instant_at_restore=bool(physical and physical['finger_reference_changed'] is False),
            first_actual_reference_continues_source=bool(physical and physical['first_command_matches_last_applied']),
            preflight_evidence='raw/preflight/observation_preflight.json' if preflight else None,
            source_step=st['source_step'],source_time_s=st['simulation_time_s']),
        'NATIVE_NONZERO_PLAN': dict(status='PASS' if native else 'BLOCKED',
            evidence='plans/native_admission.json' if native else None,
            reference_samples=(native or {}).get('checked_reference_count',0)),
        'PHYSICAL_OBSERVATION_EXECUTION': dict(status=('PASS' if physical and physical['physical_component_completed']
            else 'PARTIAL' if physical_steps else 'BLOCKED'),trials=attempts,steps=physical_steps,
            termination=(physical or {}).get('termination_reason'),evidence='raw/physical/observation_result.json' if physical else None),
        'RGBD_CAPTURE_AND_DELIVERY':dict(status=('PASS' if online and readback and readback['archive_original_frames']>0
            and online['frame_count']==online['frames_used']==readback['archive_original_frames'] else 'PARTIAL' if preview else 'BLOCKED'),
            preview_frames=(preview or {}).get('frame_count',0),physical_exposures=len(acquisitions),
            consumed=(online or {}).get('frames_used',0),scope='lockstep in one monotonic clock domain'),
        'YOLO_ANCHOR':dict(status=('PASS' if online and online['anchor_count']>0 else 'NOT_OBTAINED' if online else 'NOT_RUN'),
            anchor_count=(online or {}).get('anchor_count',0),actual_calls=(online or {}).get('yolo_scheduled',0)),
        'TRACKING_AND_Q1':dict(status=('PASS' if online and online['anchor_count']>0 and online['v1_updates']+online['v2_updates']>0
            else 'NOT_EVALUABLE_NO_ANCHOR' if online else 'NOT_RUN'),
            v1_updates=(online or {}).get('v1_updates',0),v2_updates=(online or {}).get('v2_updates',0),
            q1_counts=(online or {}).get('q1_counts'),no_anchor_diagnostics_archived=bool(online)),
        'ONLINE_OFFLINE_RECONCILIATION':dict(status=('PASS' if offline and 'PASS' in str(offline.get('status',''))
            else 'PARTIAL' if offline else 'NOT_RUN_NO_ONLINE_OBSERVATIONS'),
            evidence='results/offline_reconciliation.json' if offline else None),
    }
    pretty(root/'results/acceptance.json',dict(task_id='SIM-VT-OBS-PILOT-01',acceptance=stat,
        original_gate1='BLOCKED_AT_GATE_1',formal_m0_m6='HOLD',q1_frozen=True,new_t1_t6_groups=0,
        hardware_connected=False,stop_after_single_attempt=True))
    pretty(root/'figure_manifest.json',figure_manifest)
    columns=('figure_id','artifact','sha256','source_data','source_data_sha256','generator','generator_sha256',
             'configuration','configuration_sha256','run_id','frame_id','source_step_begin','source_step_end',
             'sim_time_begin','sim_time_end','model_sha256','starting_state_sha256')
    origin=ref('evidence/observed_start.json')['sha256']
    def line(ident,dst,src,gen,conf,observe_id,frame_id,first,last,t0,t1):
        dst,src,gen,conf=map(ensure,(dst,src,gen,conf))
        return ident,dst['path'],dst['sha256'],src['path'],src['sha256'],gen['path'],gen['sha256'],conf['path'],conf['sha256'],observe_id,frame_id,first,last,t0,t1,st['model_sha256'],origin
    time_of={r['source_step']:r['simulation_time_s'] for r in trace}
    with (root/'data_lineage.csv').open('x',encoding='utf-8',newline='') as f:
        table=csv.writer(f);table.writerow(columns)
        for figure in figures:
            a,b=figure['source_step_min'],figure['source_step_max']
            for output in figure['outputs'].values():
                for source in figure['source']:
                    for config in figure['configs']:
                        table.writerow(line(figure['figure_id'],output,source,figure['generator'],config,figure['run_id'],
                            '',a,b,time_of.get(a),time_of.get(b)))
        for shot in shots:
            n=shot['source_step']; t=shot['simulation_time']
            table.writerow(line(shot['figure_id'],shot['output'],shot['snapshot'],shot['generator'],
                ref('configs/observation_vision.json'),shot['run_id'],'',n,n,t,t))

    evidence=[
        'evidence/observed_start.json','configs/last_applied_reference.json','audit/locked_inputs.json',
        'configs/observation_vision.json','plans/native_admission.json','plans/reference_trajectory.json',
        'raw/preflight/observation_preflight.json','raw/physical/trajectory.jsonl','raw/physical/observation_result.json',
        'raw/physical/vision/frames.jsonl','raw/physical/vision/detections.jsonl',
        'raw/physical/vision/tracking_q1.jsonl','supervision/frames.jsonl',
        'screenshots/manifest.json','results/acceptance.json','results/archive_orchestration_audit.json',
        'results/offline_reconciliation.json','figure_manifest.json','data_lineage.csv','复现说明.md',
        'reports/SIM-VT-OBS-PILOT-01_总报告.md']
    pretty(root/'manifest.json',dict(schema=1,task_id='SIM-VT-OBS-PILOT-01',version_id=root.name,run_id=run_id,
        source_group_id=st['source_group_id'],continuation_of=st['run_id'],new_independent_source_groups=0,
        frozen_model=ref('models/frozen_scene/model.xml'),physical_attempts=attempts,mj_steps=physical_steps,
        online_frames=len(acquisitions),archived_targets_only_for_evaluation=True,formal_m0_m6='HOLD',
        evidence=[ref(name) for name in evidence if (root/name).is_file()],
        windows_zip='handoff/Windows_手动交接_'+root.name+'.zip',fixed_q1=True,hardware_connected=False))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True)
    final(parser.parse_args().root.resolve())


if __name__=='__main__':
    main()
