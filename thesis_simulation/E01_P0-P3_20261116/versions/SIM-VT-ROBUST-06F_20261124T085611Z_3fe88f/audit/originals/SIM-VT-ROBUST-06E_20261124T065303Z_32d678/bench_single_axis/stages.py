"""Produce a reference-only stage plan and audit where the nominal arm actually is at return."""
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'controller_integration'))
from source06e import *
def main():
    rt=read(ROOT/'bench_single_axis/trajectory_design.json');ti=rows(ROOT/'bench_single_axis/single_axis_trajectory.csv');p=read(source(D,'settling_criteria/policy.json'))
    assert len(ti)==247
    r0=float(ti[0]['reference_1']);q0=float(ti[0]['feedback_1'])
    stage=[('initial_hold',0,1),('J1_positive',1,76),('J1_reverse',76,170),('J1_return',170,245),('reference_return_hold',245,246)]
    collected=[]
    for s,a,b in stage:
        head,tail=ti[a],ti[b]
        collected.append(dict(stage=s,first=a,last=b,reference_duration_s=(b-a)*.002,
            command_J1_at_end_relative_rad=float(tail['reference_1'])-r0,actual_graph_J1_at_end_relative_rad=float(tail['feedback_1'])-q0,
            actual_graph_J1_speed_at_end_rad_s=float(tail['feedback_velocity_1']),fixed_other_command_columns=7,
            physical_integrations=0))
    csvtable('bench_single_axis/plan_phases.csv',collected)
    stamp('bench_single_axis/plan.json',dict(scenario='local no-obstacle eight-axis stop research bench, J1-only reference change',
         start_source_state_raw_sha256=rt['state'],path_sha256=rt['path'],reference_rows_including_two_one_interval_holds=247,
         setup='new independent sandbox/immutable model and full 108-state identity before any future candidate motion; restore permission separate',
         static_plan=collected,normal_stop_after_row=246,stress_stop_after_each_row=list(range(247)),
         one_reference_can_commit_before_stop_flag=True,one_already_started_native_interval_budgeted=True,
         software_step_period_s=p['dt_ns']*1e-9,required_dwell_s=p['dwell_ns']*1e-9,required_hold_s=p['additional_hold_ns']*1e-9,
         geometric_guard='all 85 frozen mesh-pair lower bounds for the entire certified joint position domain; cancel if leave domain',
         stop_if=['nonfinite state or warmstart','nonmatching identity','native port refusal','missing current stamped actual velocity or pose',
                  'loss of ownership or changed references','bound or collision violation','watchdog/queue/disk/parent failure'],
         deployment_role='planning and interval evaluation only; no accepted future trial id or executable reference writer',
         physical_steps=0,dispatches=0,retry=0))
if __name__=='__main__':main()
