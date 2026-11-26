"""Read-only coverage audit of component evidence, never a grasp-success oracle.

Explicitly separate proposed scenes, geometric eligibility and physical holds.
No simulator or production algorithm is imported and no new trial is started.
"""
import argparse
from collections import Counter, defaultdict
import json
import math
from pathlib import Path

from .evidence import reference, write_new


def audit(catalog, rounds):
    if catalog.get('real_mj_step_calls') != 0 or catalog.get('full_grasp_trials') != 0:
        raise ValueError('expected a geometry-only catalog, not task results')
    cases=catalog['cases'];seen=set();regions=defaultdict(lambda: [0,0])
    poses=defaultdict(lambda: [0,0]);faces=defaultdict(set);dimensions=set()
    rejected=Counter();passed=0
    for case in cases:
        identity=case['case_id']
        if identity in seen:raise ValueError('duplicate catalog case')
        seen.add(identity)
        if case.get('grasp_executed') is not False or case.get('grasp_success') is not None:
            raise ValueError('geometry catalog cannot claim grasp execution or success')
        region=tuple(case['image_region']);pose=case['pose_group']
        if len(region)!=2 or any(type(x) is not int or not 0<=x<3 for x in region):
            raise ValueError('invalid image region')
        eligible=case['center_and_visibility_preflight_passed']
        if type(eligible) is not bool or (eligible and case['first_rejection'] is not None):
            raise ValueError('contradictory geometric outcome')
        if not eligible and not case['first_rejection']:
            raise ValueError('missing first rejection')
        passed+=int(eligible);regions[region][0]+=1;regions[region][1]+=int(eligible)
        poses[pose][0]+=1;poses[pose][1]+=int(eligible)
        if not eligible:rejected[case['first_rejection']]+=1
        if 'object_support_axis' in case:faces[region].add(case['object_support_axis'])
        if 'private_nominal_dimensions_m' in case:
            dimensions.add(tuple(sorted(case['private_nominal_dimensions_m'])))
    if passed!=catalog['valid_centered_initializations']:
        raise ValueError('catalog summary disagrees with individual cases')
    round_keys=set();steps=0;sim=step_wall=0.;qualified=0;terminations=Counter()
    for row in rounds:
        key=(row['run_id'],row['cycle'])
        if key in round_keys:raise ValueError('duplicate physical round')
        round_keys.add(key)
        if (row.get('full_autonomous_grasp') is not False or row.get('success') is not None
                or row.get('grasp_status')!='BLOCKED'):
            raise ValueError('component-only audit cannot certify task outcomes')
        m=row['metrics'];n=m['physical_steps'];duration=m['simulated_sec'];wall=m['step_wall_sec']
        if (type(n) is not int or n<0 or not math.isfinite(duration) or duration<0
                or not math.isfinite(wall) or wall<0 or (n==0 and duration!=0)):
            raise ValueError('invalid physical measurements')
        steps+=n;sim+=duration;step_wall+=wall;qualified+=int(row['stability_qualified'])
        terminations[row['termination']]+=1
    return dict(schema=1,kind='component_evidence_coverage_audit',
        geometry=dict(proposed=len(cases),eligible=passed,rejected=len(cases)-passed,
            first_rejections=dict(rejected),
            by_image_region=[dict(column=k[0],row=k[1],proposed=v[0],eligible=v[1],
                proposed_resting_faces=sorted(faces[k])) for k,v in sorted(regions.items())],
            by_pose_group=[dict(group=k,proposed=v[0],eligible=v[1]) for k,v in sorted(poses.items())],
            nominal_object_size_families=len(dimensions) if dimensions else None,
            full_pixel_visibility_verified=False,supplemental_reachability_verified=False),
        physical_components=dict(rounds=len(rounds),stability_qualified=qualified,
            terminations=dict(terminations),real_mj_step_calls=steps,simulation_time_sec=sim,
            step_wall_sec=step_wall,aggregate_physics_only_rtf=sim/step_wall if step_wall else None),
        complete_unknown_grasp=dict(trials=0,successes=None,success_rate=None,
            holdout_trials=0,perturbation_trials=0,robustness_accepted=False,
            deployment_eligible=False,success_criteria_modified=False),
        unverified_dimensions=['different opaque object shapes and dimensions',
            'eligible initial joint poses with complete motion and supplemental-view reachability',
            'all interior image regions with verified full-object visibility',
            'similar object/background color and illumination variation',
            'depth noise, support missingness, timestamp preservation and communication latency',
            'frozen algorithm evaluated on withheld scene seeds',
            'complete production task, measured closure and retained physical failures'],
        acceptance_method=['freeze algorithm/configuration/model and existing success criteria before trials',
            'report every planned case, admission rejection, task failure, safety stop, timeout and unexecuted case',
            'report nominal and disturbed performance per factor and separately for held-out scenes',
            'no task rate or confidence interval without actual comparable completed task trials',
            'no automatic hardware deployment or gate changes'])


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--catalog',type=Path,required=True)
    parser.add_argument('--physical-result',type=Path,action='append',default=[])
    parser.add_argument('--output',type=Path,help='explicit new SSD report directory; default stdout only')
    args=parser.parse_args()
    paths=[args.catalog,*args.physical_result]
    sources=[reference(path) for path in paths]
    values=[json.loads(path.read_bytes()) for path in paths]
    result=audit(values[0],values[1:]);result['sources']=sources
    # Guard against a producer updating evidence between digest and read.
    if sources!=[reference(path) for path in paths]:raise ValueError('input evidence changed while reading')
    result.update(real_mj_step_calls_added=0,production_modified=False,hardware_connected=False)
    if args.output:
        from .isolation import _storage
        storage,binding=_storage(args.output,'ssd');args.output.mkdir()
        result['storage_binding']=binding
        write_new(args.output/'results.json',result)
        (args.output/'analysis_summary.md').write_text(
            '# 泛化覆盖审计\n\n本报告只读取既有结果，新增物理步为 0。场景预检、持位与完整抓取分开计数。\n\n'
            +json.dumps(result,ensure_ascii=False,indent=2)+'\n')
        (args.output/'events.jsonl').write_text(json.dumps(dict(event='coverage_audited',sources=sources))+'\n')
        storage.validate(args.output,expected=binding)
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
