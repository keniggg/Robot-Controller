"""One frozen original/cached projection comparison; actual checked dynamics."""
import argparse
import itertools
import json
import os
from pathlib import Path

from .closure_phase import evaluator_class
from .evidence import checked_path,reference,write_new
from .prediction_records import open_prediction_trace


def compare_reports(first,second):
    worst=0.;count=0;differences=[]
    with open_prediction_trace(checked_path(first['trace']),'rt') as a,open_prediction_trace(checked_path(second['trace']),'rt') as b:
        for x,y in itertools.zip_longest(a,b):
            count+=1
            if x is None or y is None:
                differences.append(dict(step=count,reason='length differs'));break
            left,right=json.loads(x),json.loads(y)
            gap1=left['gripper'].pop('measured_inner_gap_m');gap2=right['gripper'].pop('measured_inner_gap_m')
            worst=max(worst,abs(gap1-gap2))
            same_guards=(gap1>.05+1e-9)==(gap2>.05+1e-9) and (0.<gap1<=.05)==(0.<gap2<=.05)
            left.pop('mj_step_wall_ns');right.pop('mj_step_wall_ns')
            if left!=right or not same_guards:
                differences.append(dict(step=count,other_fields_equal=left==right,gap_checks_equal=same_guards))
                if len(differences)>=10:break
    physical_equal=(not differences and count==first['prediction_mj_step_calls']==second['prediction_mj_step_calls']
        and first['final_state_sha256']==second['final_state_sha256'])
    return dict(all_physical_fields_equal_except_derived_gap=physical_equal,checked_steps=count,
        max_gap_roundoff_m=worst,gap_hard_limit_verdicts_equal=not differences,
        first_differences=differences,passed=physical_equal and worst<=1e-12
        and first['phase_validation']['ok'] and second['phase_validation']['ok'])


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reference-result',type=Path,required=True);a=parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX')!='1':raise RuntimeError('kernel isolation required')
    source=json.loads(a.reference_result.read_bytes());payload=json.loads(checked_path(source['request']).read_bytes())
    root=Path(os.environ['SIMULATION_VALIDATION_OUTPUT']);reports=[];refs=[]
    for method in ('original','cached'):
        owner=evaluator_class()(scene_manifest=source['scene_manifest'],parameter_record=source['parameter_record'],
            aperture_projection=method)
        response=owner.evaluate(payload,now_sec=source['now_sec'],timeout_sec=40.,output=root/method)
        reports.append(json.loads(checked_path(response['report']).read_bytes()));refs.append(response['report'])
    comparison=compare_reports(*reports)
    timing=[dict(method=method,wall_sec=r['wall_sec'],process_cpu_sec=r['process_cpu_sec'],
        measured_state_sec=r['measured_timings']['categories']['state_measurement']['total_sec'],
        physics_step_sec=r['physics_step_wall_sec'],steps=r['prediction_mj_step_calls'])
        for method,r in zip(('original','cached'),reports)]
    write_new(root/'results.json',dict(kind='frozen_aperture_projection_comparison',
        reference_result=reference(a.reference_result),reports=refs,timing=timing,
        maximum_runs=2,automatic_retry=False,hardware_connected=False,lift_tested=False,full_task_success=None,**comparison))
    print(json.dumps(dict(timing=timing,**comparison)))


if __name__=='__main__':main()
