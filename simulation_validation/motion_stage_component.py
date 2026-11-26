"""Continue an isolated physical task stage from an immutable measured checkpoint.

The production state machine is not impersonated. Its open target and original
gripper command conversion are reused; a candidate virtual driver interpolates
the setpoint over the configured open wait. All original A dynamics are retained.
"""
import argparse
import json
import math
import os
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from .evidence import reference,write_new
from .trajectory_component import ARM,checked,SourceSpline,hold_point


def prepare_open(baseline_path,output):
    from alicia_flexible_grasp.robot.gripper_commander import GripperCommander
    baseline=json.loads(baseline_path.read_bytes())
    if not baseline.get('trajectory_component',{}).get('passed'):
        raise ValueError('qualified actual pregrasp endpoint required')
    configuration=json.loads(checked(baseline['configuration']).read_bytes())
    preparation_ref=configuration['trajectory_component']
    preparation=json.loads(checked(preparation_ref).read_bytes())
    params=json.loads(checked(preparation['configuration']).read_bytes())['parameters']
    goal=params['/gripper/open_position_m'];duration=params['/gripper/open_wait_sec']
    if not math.isfinite(goal) or not 0.<goal<=.05 or not 0.<duration<=10.:
        raise ValueError('invalid source open target/wait')
    latest=baseline_path.parent.parent/'latest.json';snapshot=json.loads(latest.read_bytes())
    if snapshot['run_id']!=baseline['run_id'] or snapshot['mode']!='finished_mj_step':
        raise ValueError('closed actual checkpoint required')
    measured=baseline['observed']['last'];gap=measured['joint_qpos'][7]-measured['joint_qpos'][6]
    published=[]
    commander=SimpleNamespace(last_positions=list(measured['ctrl'][:6])+[gap],
        publish=lambda positions:published.append(list(positions)))
    gripper=GripperCommander(commander,min_m=0.,max_m=.05)
    gripper.set_position(goal,arm_positions=measured['ctrl'][:6])
    if len(published)!=1 or published[0][-1]!=goal:
        raise ValueError('source gripper conversion did not preserve target')
    result=dict(schema=1,kind='source_gripper_open_component',prepared=True,
        checkpoint=reference(latest),baseline=reference(baseline_path),
        original_pregrasp_preparation=preparation_ref,configuration=preparation['configuration'],
        original_gripper_source=reference(Path(__file__).resolve().parents[1]/
            'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/gripper_commander.py'),
        source=reference(Path(__file__)),model_sha256=snapshot['model_sha256'],
        source_simulation_time_sec=snapshot['simulation_time_sec'],source_producer_utc_ns=snapshot['producer_utc_ns'],
        target_opening_m=goal,source_published_joint_command=published[0],
        transition_sec=duration,settle_after_sec=4.,required_sim_sec=duration+4.,
        opening_tolerance_m=params['/gripper/open_skip_tolerance_m'],
        controller_assumption='uncalibrated virtual driver: original Noetic spline over source open_wait_sec; control references only',
        criteria='unchanged physical limits, no unexpected contact, settled within original open_skip_tolerance_m',
        success=None,complete_task_trials=0,hardware_connected=False)
    write_new(output/'results.json',result)
    print(json.dumps({k:result[k] for k in ('kind','target_opening_m','transition_sec','required_sim_sec')},ensure_ascii=False))


def prepare_descent(probe_path,output):
    from alicia_flexible_grasp_supervisor.srv import CheckContactSequenceRequest
    from alicia_flexible_grasp.grasp.rich_plan_integrity import pose_values
    from alicia_flexible_grasp.grasp.endpoint_tolerance import measured_position_tolerance
    probe=json.loads(probe_path.read_bytes())
    if probe.get('status')!='qualified_planning_component' or probe.get('first_failure_stage') is not None:
        raise ValueError('both nominal/compensated full-curve checks must pass before descent')
    prepared=json.loads(checked(probe['source_preparation']).read_bytes())
    request=CheckContactSequenceRequest().deserialize(checked(prepared['source_request']).read_bytes())
    params=json.loads(checked(prepared['configuration']).read_bytes())['parameters']
    config={k[len('/grasp/'):]:v for k,v in params.items() if k.startswith('/grasp/')}
    snapshot=json.loads(checked(probe['endpoint_snapshot']).read_bytes())
    duration=probe['command']['duration_sec']
    result=dict(schema=1,kind='source_contact_descent_component',prepared=True,
        checkpoint=probe['endpoint_snapshot'],baseline=probe['baseline'],
        original_pregrasp_preparation=probe['source_preparation'],configuration=prepared['configuration'],
        source=reference(Path(__file__)),prepared_contact_probe=reference(probe_path),
        trajectory=probe['command']['trajectory'],model_sha256=snapshot['model_sha256'],
        source_simulation_time_sec=snapshot['simulation_time_sec'],source_producer_utc_ns=snapshot['producer_utc_ns'],
        joint_velocity_limits_rad_s=prepared['joint_velocity_limits_rad_s'],
        transition_sec=duration,settle_after_sec=4.,required_sim_sec=math.ceil((duration+4.)/.002)*.002,
        goal_pose=pose_values(request.plan.poses[2]),
        position_tolerance_m=measured_position_tolerance(config,'unknown_tabletop'),
        orientation_tolerance_rad=math.radians(config.get('measured_endpoint_orientation_tolerance_deg',5.)),
        criteria='unchanged physical limits, no unexpected contact, settled within source general measured endpoint tolerances',
        later_precision_and_close_gate_evaluated=False,
        success=None,complete_task_trials=0,hardware_connected=False)
    checked(result['trajectory']);write_new(output/'results.json',result)
    print(json.dumps({k:result[k] for k in ('kind','transition_sec','required_sim_sec')},ensure_ascii=False))


class MotionStage:
    def __init__(self,record,context,duration):
        self.c=context;self.record=Path(record);self.config=json.loads(self.record.read_text());cfg=self.config
        if cfg.get('kind') not in ('source_gripper_open_component','source_contact_descent_component') or not cfg.get('prepared'):
            raise ValueError('prepared source motion stage required')
        self.is_descent=cfg['kind']=='source_contact_descent_component'
        for field in ('checkpoint','baseline','configuration','source','original_pregrasp_preparation'):
            checked(cfg[field])
        if self.is_descent:
            probe=json.loads(checked(cfg['prepared_contact_probe']).read_bytes())
            if (probe.get('status')!='qualified_planning_component' or probe['command']['trajectory']!=cfg['trajectory']
                    or probe['endpoint_snapshot']!=cfg['checkpoint']):
                raise ValueError('descent proof/curve/checkpoint identity changed')
        else:checked(cfg['original_gripper_source'])
        self.snapshot=json.loads(checked(cfg['checkpoint']).read_bytes())
        if cfg['model_sha256']!=context['manifest']['model_sha256'] or self.snapshot['model_sha256']!=cfg['model_sha256']:
            raise ValueError('checkpoint model differs from current A physics')
        if len(self.snapshot['state'])!=context['manifest']['state_size'] or not np.isfinite(self.snapshot['state']).all():
            raise ValueError('invalid checkpoint state layout')
        if duration+1e-9<cfg['required_sim_sec']:
            raise ValueError('stage budget insufficient')
        mj=context['mj'];model=context['model'];data=mj.MjData(model)
        self.restore(data)
        self.start=np.array([data.ctrl[i] for i in context['actuators']])
        context['targets'][:]=self.start
        self.final=self.start.copy()
        if self.is_descent:
            from moveit_msgs.msg import RobotTrajectory
            curve=RobotTrajectory().deserialize(checked(cfg['trajectory']).read_bytes())
            if np.max(np.abs(np.asarray(curve.joint_trajectory.points[0].positions)-self.start[:6]))>1e-9:
                raise ValueError('descent curve desired-hold start differs from measured checkpoint')
            self.spline=SourceSpline(curve,hold_point(self.start[:6]),cfg['joint_velocity_limits_rad_s'])
            self.final[:6]=self.spline.final
        else:
            self.final[-2:]=[-cfg['target_opening_m']/2.,cfg['target_opening_m']/2.]
            from alicia_flexible_grasp.robot.observation_path_guard import segment_coefficients
            a=SimpleNamespace(positions=self.start[-2:],velocities=[0.,0.],accelerations=[0.,0.])
            b=SimpleNamespace(positions=self.final[-2:],velocities=[0.,0.],accelerations=[0.,0.])
            self.coefficients=segment_coefficients(a,b,cfg['transition_sec'],2)
        self.phase='initialized';self.velocity=np.zeros(6)

    def restore(self,data):
        mj,model=self.c['mj'],self.c['model']
        mj.mj_setState(model,data,np.asarray(self.snapshot['state'],float),self.c['spec'])
        non_time_spec=int(self.c['spec']) & ~int(mj.mjtState.mjSTATE_TIME)
        before=np.empty(mj.mj_stateSize(model,non_time_spec));mj.mj_getState(model,data,before,non_time_spec)
        # Explicit experiment initialization only. Preserve measured joint,
        # free object, velocities, warm starts and control; new session time 0.
        data.time=0.
        after=np.empty_like(before);mj.mj_getState(model,data,after,non_time_spec)
        if not np.array_equal(before,after):raise ValueError('checkpoint initialization changed non-time state')
        if np.any(data.qfrc_applied) or np.any(data.xfrc_applied):
            raise ValueError('checkpoint contains applied forces')

    def command(self,seconds):
        from alicia_flexible_grasp.robot.observation_path_guard import _polynomial
        if not math.isfinite(seconds) or seconds<0.:raise ValueError('invalid stage time')
        if self.is_descent:
            target=self.final.copy();target[:6],self.velocity=self.spline.sample(seconds)
            if any(abs(v)>self.config['joint_velocity_limits_rad_s'][n]+1e-12 for n,v in zip(ARM,self.velocity)):
                raise RuntimeError('COMMAND_SPLINE_SPEED_LIMIT')
            self.phase='contact_descent_motion' if seconds<self.spline.duration else 'contact_descent_hold'
            return target
        target=self.final.copy();self.phase='gripper_open_hold'
        if seconds<self.config['transition_sec']:
            self.phase='gripper_open_motion'
            target[-2:]=_polynomial(self.coefficients,seconds/self.config['transition_sec'])
        return target

    def status(self,phase=None):
        phase=phase or self.phase
        if self.is_descent:
            return dict(kind=self.config['kind'],current_phase=phase,autonomous_grasp_started=False,
                summary='原程序下降轨迹及实测反馈补偿：真实 mj_step 运动',
                stages=[dict(id='pregrasp',label='预抓取物理运动',status='completed'),
                        dict(id='open',label='50mm 开夹反馈',status='completed'),
                        dict(id='descent',label='下降与终点反馈',status='running' if phase.startswith('contact_descent') else 'stopped'),
                        dict(id='close',label='闭合与保持',status='not_started')],
                blockers=['当前按物理阶段排错；完整生产状态机尚未贯通'])
        return dict(kind=self.config['kind'],current_phase=phase,autonomous_grasp_started=False,
            summary='从真实预抓取终点继续开夹；接下来按实测开口重新检查下降',
            stages=[dict(id='pregrasp',label='预抓取物理运动',status='completed'),
                    dict(id='open',label='原配置 50mm 开夹',status='running' if phase.startswith('gripper_open') else 'stopped'),
                    dict(id='descent',label='下降／闭合',status='not_started')],
            blockers=['完整任务状态机及动态孪生接线仍未验收；当前是物理阶段诊断'])

    def evaluate(self,measurement,termination,simulated):
        if measurement is None:return dict(passed=False,termination=termination)
        if self.is_descent:
            from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk
            from alicia_flexible_grasp.robot.pregrasp_compensation import pose_matrix
            params=json.loads(checked(self.config['configuration']).read_bytes())['parameters']
            fk=SerialUrdfFk(params['/robot_description'],ARM)
            actual=fk(measurement['joint_qpos'][:6]);goal=pose_matrix(self.config['goal_pose'])
            position=float(np.linalg.norm(actual[:3,3]-goal[:3,3]))
            angle=math.acos(float(np.clip((np.trace(actual[:3,:3].T@goal[:3,:3])-1.)/2.,-1.,1.)))
            speed=max(abs(v) for v in measurement['joint_qvel'][:6])
            return dict(passed=bool(termination=='completed' and simulated+1e-9>=self.config['required_sim_sec']
                and position<=self.config['position_tolerance_m'] and angle<=self.config['orientation_tolerance_rad'] and speed<=.01),
                termination=termination,measured_goal_position_error_m=position,measured_goal_orientation_error_rad=angle,
                position_tolerance_m=self.config['position_tolerance_m'],orientation_tolerance_rad=self.config['orientation_tolerance_rad'],
                measured_tool_transform=actual.tolist(),source_visual_goal=self.config['goal_pose'],
                final_arm_speed_rad_s=speed,later_precision_and_close_gate_evaluated=False,
                complete_task_trials=0,grasp_success=None,execution_authorized=False)
        gap=measurement['joint_qpos'][7]-measurement['joint_qpos'][6]
        error=abs(gap-self.config['target_opening_m'])
        speed=max(abs(v) for v in measurement['joint_qvel'])
        return dict(passed=bool(termination=='completed' and simulated+1e-9>=self.config['required_sim_sec']
            and error<=self.config['opening_tolerance_m'] and speed<=.01),termination=termination,
            final_public_gap_m=gap,final_cad_aperture_m=measurement['aperture_m'],
            target_opening_m=self.config['target_opening_m'],opening_error_m=error,
            opening_tolerance_m=self.config['opening_tolerance_m'],final_max_joint_speed=speed,
            complete_task_trials=0,grasp_success=None,execution_authorized=False)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    inputs=parser.add_mutually_exclusive_group(required=True)
    inputs.add_argument('--baseline',type=Path)
    inputs.add_argument('--contact-probe',type=Path)
    args=parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX')!='1':raise RuntimeError('kernel isolation required')
    output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    if args.baseline:prepare_open(args.baseline,output)
    else:prepare_descent(args.contact_probe,output)


if __name__=='__main__':main()
