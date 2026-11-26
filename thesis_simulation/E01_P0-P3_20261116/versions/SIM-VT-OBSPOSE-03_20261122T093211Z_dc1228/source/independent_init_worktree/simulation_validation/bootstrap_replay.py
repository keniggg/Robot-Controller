"""Re-run the original bootstrap prefix on an existing bound evidence receipt."""
import argparse
import json
import os
from pathlib import Path

from .evidence import digest, read_json, reference, write_new


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--receipt',type=Path,required=True)
    args=parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX')!='1':
        raise RuntimeError('isolated entry required')
    import rospy
    from moveit_msgs.msg import RobotTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    from alicia_flexible_grasp.robot.actuation_bootstrap import bounded_observation_prefix
    evidence=read_json(reference(args.receipt))
    source=evidence['sources']
    recorded=read_json(source['r4_fresh_moveit_result'])
    states=read_json(source['r4_controller_states'])
    trajectory=recorded['message']['result']['planned_trajectory']['joint_trajectory']
    state=states[0]['message']
    if not all(row['message']['desired']==state['desired'] and
               row['message']['actual']['positions']==state['actual']['positions'] for row in states):
        raise ValueError('recorded reference bracket changed; cannot pick an arbitrary origin')
    def point(value):
        result=JointTrajectoryPoint()
        for key in ('positions','velocities','accelerations','effort'):
            setattr(result,key,value.get(key,[]))
        ns=value.get('time_from_start',0)
        result.time_from_start=rospy.Duration(ns//10**9,ns%10**9)
        return result
    plan=RobotTrajectory()
    plan.joint_trajectory.joint_names=trajectory['joint_names']
    plan.joint_trajectory.points=[point(p) for p in trajectory['points']]
    header=trajectory.get('header',{})
    plan.joint_trajectory.header.seq=header.get('seq',0)
    plan.joint_trajectory.header.frame_id=header.get('frame_id','')
    ns=header.get('stamp_ns',0)
    plan.joint_trajectory.header.stamp=rospy.Time(ns//10**9,ns%10**9)
    before=digest(recorded)
    results=[]
    for repetition in range(2):
        try:
            prefix=bounded_observation_prefix(plan,controller_reference=point(state['desired']),
                measured_origin=state['actual']['positions'])
            outcome=dict(accepted=True,point_count=len(prefix.joint_trajectory.points))
        except ValueError as exc:
            outcome=dict(accepted=False,error_type=type(exc).__name__,reason=str(exc))
        results.append(outcome)
    expected=evidence['results']['R4']['error']['message']
    passed=(results[0]==results[1] and not results[0]['accepted'] and
        results[0].get('reason')==expected and digest(recorded)==before)
    result=dict(schema=1,kind='original_bootstrap_component_failure_reproduction',passed=passed,
        receipt=reference(args.receipt),trajectory_ref=source['r4_fresh_moveit_result'],
        controller_ref=source['r4_controller_states'],results=results,
        source_trajectory_point_count=len(trajectory['points']),
        controller_bracket_messages=len(states),source_message_timestamps_preserved=True,
        controller_reference_rebased=False,safety_thresholds_modified=False,
        retiming_or_path_planning_executed=False,motion_dispatched=False,
        physical_simulation=False,end_to_end_task=False)
    write_new(Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])/'bootstrap_result.json',result)
    print(json.dumps(result,ensure_ascii=False,indent=2))
    return 0 if passed else 1


if __name__=='__main__':
    raise SystemExit(main())
