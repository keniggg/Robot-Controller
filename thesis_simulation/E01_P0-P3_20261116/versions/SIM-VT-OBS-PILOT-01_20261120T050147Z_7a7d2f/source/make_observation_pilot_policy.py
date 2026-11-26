"""Freeze exact reviewed run inputs and the separately measured wall budget."""
import argparse
import hashlib
import json
import math
from pathlib import Path

SNAPSHOT = 'ebfd21f0bb9df641f6f8080820014ed422e071406f9585381ac15d101138290f'


def read(path):
    return json.loads(path.read_bytes())


def freeze(root, wall_limit, vision_config, preview_receipt, basis):
    def ref(name):
        rel = Path(name)
        if rel.is_absolute() or '..' in rel.parts:
            raise ValueError('expected version-relative path: '+str(rel))
        file = root/rel
        if root not in file.resolve(strict=True).parents:
            raise ValueError('expected independent version input: '+str(rel))
        return {'path': rel.as_posix(), 'sha256': hashlib.sha256(file.read_bytes()).hexdigest()}

    prior = read(root/'evidence/control_handoff_policy.json')
    source = read(root/'evidence/observed_start.json')
    tr = read(root/'plans/reference_trajectory.json')
    native = read(root/'plans/native_admission.json')
    preview = read(root/preview_receipt)
    start = ref('evidence/observed_start.json')
    reference = ref('plans/reference_trajectory.json')
    vision = ref(vision_config)
    prior_source = 'source1562_noncontact_observation_pilot'
    inputs = {k:ref(prior[k]['path']) for k in (
        'model','historical_fixture','source_initial_configuration','carton_geometry_profile','settling_policy')}
    if inputs['model'] != prior['model']:
        raise ValueError('frozen scene not byte exact')
    assets = [ref(a['path']) for a in prior['model_assets']]
    if assets != prior['model_assets']:
        raise ValueError('frozen scene assets not byte exact')
    if start['sha256'] != SNAPSHOT or native['source_sha256'] != SNAPSHOT or source['source_step'] != 228:
        raise ValueError('must restore CONTROL-HANDOFF raw/hold/end_snapshot.json')
    n = len(tr['samples'])-1
    if not (0 < n <= 5000 and native['status']=='PASS' and native['reference_sha256']==reference['sha256']
            and native['checked_reference_count']==n+1):
        raise ValueError('native checked trajectory unavailable')
    if preview['status'] != 'PREVIEW_COMPLETE':
        raise ValueError('actual zero-step RGB-D/YOLO preview missing')
    if not (math.isfinite(wall_limit) and wall_limit>0 and basis.strip()):
        raise ValueError('declare positive budget and measured render/inference basis')
    return dict(schema=1,kind=prior_source,model_assets=assets,**inputs,source_snapshot=start,
        source_hold_result=ref('evidence/control_handoff_result.json'),
        source_hold_acceptance=ref('evidence/control_handoff_acceptance.json'),
        settle_geometry_receipt=ref('evidence/settle03_restore_independent_link.json'),
        last_applied_reference=ref('configs/last_applied_reference.json'),reference_trajectory=reference,
        native_admission=ref('plans/native_admission.json'),
        source_step=source['source_step'], initial_simulation_time_s=source['simulation_time_s'],
        source_group_id=source['source_group_id'], continuation_of=source['run_id'],
        target_continuation=prior['target_continuation'], camera_name='unknown_rgbd',
        trial_count_max=1,hardware_connected=False,production_motion_authority=False,
        vision_config=vision,vision_preview_receipt=ref(preview_receipt), wall_budget_basis=basis,
        budget=dict(dt_s=.002,max_steps=n,wall_limit_s=wall_limit,
            step_wall_limit_s=prior['budget']['step_wall_limit_s'],progress_watchdog_s=prior['budget']['progress_watchdog_s']),
        runtime_scope='one noncontact observation from actual settled state; frozen six-axis positions; fixed independent finger commands',
        sampling_scope='reference sample k is applied from restored boundary k before integrating to boundary k+1',
        timing_scope='study virtual sensor inference is lockstep within one monotonic clock; no realtime latency claim')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True)
    parser.add_argument('--wall-sec',type=float,required=True)
    parser.add_argument('--wall-basis',required=True)
    parser.add_argument('--vision-config',required=True)
    parser.add_argument('--preview-receipt',required=True)
    opts=parser.parse_args()
    root=opts.root.resolve(strict=True)
    data=freeze(root,opts.wall_sec,opts.vision_config,opts.preview_receipt,opts.wall_basis)
    output=root/'configs/observation_pilot_policy.json'
    with output.open('x',encoding='utf-8') as stream:
        stream.write(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print(output)

if __name__=='__main__':
    main()
