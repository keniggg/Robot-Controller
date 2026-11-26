"""A physical close stage with original fixed-width and contact predicates.

Only the A body/joint mapping and virtual setpoint transport differ from the
legacy twin. No kinematic arm holding, object binding or support motion occurs.
"""
import argparse
from dataclasses import asdict
import json
import math
import os
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from .evidence import reference,write_new
from .trajectory_component import checked
from .motion_stage_component import MotionStage


def prepare(proof_path,output):
    from alicia_flexible_grasp_supervisor.srv import CheckContactSequenceRequest
    from alicia_flexible_grasp.grasp.gripper_close_contract import fixed_close_contract
    proof=json.loads(proof_path.read_bytes())
    if not proof.get('qualified_geometry_only') or not all(v['ok'] for v in proof['checks'].values()):
        raise ValueError('original measured aperture/contact/height checks required')
    baseline_path=checked(proof['baseline']);baseline=json.loads(baseline_path.read_bytes())
    if baseline['termination']!='completed' or not baseline['trajectory_component']['passed']:
        raise ValueError('completed actual descent required')
    prep=json.loads(checked(proof['source_preparation']).read_bytes())
    req=CheckContactSequenceRequest().deserialize(checked(prep['source_request']).read_bytes())
    params=json.loads(checked(prep['configuration']).read_bytes())['parameters']
    gripper={k[len('/gripper/'):]:v for k,v in params.items() if k.startswith('/gripper/')}
    contract=fixed_close_contract(req.plan,gripper)
    if contract!=proof['fixed_close_contract']:raise ValueError('source fixed close contract changed')
    snapshot_path=baseline_path.parent.parent/'latest.json';snapshot=json.loads(snapshot_path.read_bytes())
    if snapshot['run_id']!=baseline['run_id'] or snapshot['mode']!='finished_mj_step':
        raise ValueError('actual descent checkpoint identity mismatch')
    duration=contract['close_settle_sec']
    if not .002<=duration<=10.:raise ValueError('bounded closing phase required')
    result=dict(schema=1,kind='source_fixed_close_component',prepared=True,
        geometry_proof=reference(proof_path),baseline=proof['baseline'],checkpoint=reference(snapshot_path),
        configuration=prep['configuration'],source_preparation=proof['source_preparation'],
        source=reference(Path(__file__)),model_sha256=snapshot['model_sha256'],
        fixed_close_contract=contract,preparation_sec=duration,closing_sec=duration,
        additional_hold_sec=4.,required_sim_sec=2.*duration+4.,
        controller_assumption='candidate virtual driver uses original Noetic spline over source close_settle_sec; actual finite contact evaluated',
        contact_criteria='unchanged _classify_close_contacts, _has_opposed_finger_contact_pair, MAX_SINGLE_FINGER_OBJECT_MOTION_M',
        original_physics_evaluator=reference(Path(__file__).resolve().parents[1]/'tools/mujoco_digital_twin_server.py'),
        success=None,complete_task_trials=0,hardware_connected=False)
    write_new(output/'results.json',result)
    print(json.dumps({k:result[k] for k in ('kind','fixed_close_contract','required_sim_sec')},ensure_ascii=False))


class CloseStage(MotionStage):
    def __init__(self,record,context,duration):
        self.c=context;self.record=Path(record);self.config=json.loads(self.record.read_bytes());cfg=self.config
        if cfg.get('kind')!='source_fixed_close_component' or not cfg.get('prepared'):
            raise ValueError('prepared fixed close stage required')
        for field in ('geometry_proof','baseline','checkpoint','configuration','source','source_preparation','original_physics_evaluator'):
            checked(cfg[field])
        proof=json.loads(checked(cfg['geometry_proof']).read_bytes())
        if not proof['qualified_geometry_only'] or proof['fixed_close_contract']!=cfg['fixed_close_contract']:
            raise ValueError('fixed close proof/command changed')
        self.snapshot=json.loads(checked(cfg['checkpoint']).read_bytes())
        if cfg['model_sha256']!=context['manifest']['model_sha256'] or self.snapshot['model_sha256']!=cfg['model_sha256']:
            raise ValueError('checkpoint model differs from current A physics')
        if len(self.snapshot['state'])!=context['manifest']['state_size'] or not np.isfinite(self.snapshot['state']).all():
            raise ValueError('invalid checkpoint state')
        if duration+1e-9<cfg['required_sim_sec']:raise ValueError('close/hold budget insufficient')
        self.engine=context['engine'];mj=context['mj'];model=context['model'];data=mj.MjData(model)
        self.restore(data);self.start=np.array([data.ctrl[i] for i in context['actuators']]);context['targets'][:]=self.start
        self.final=self.start.copy();gap=cfg['fixed_close_contract']['close_target_inner_gap_m'];self.final[-2:]=[-gap/2.,gap/2.]
        from alicia_flexible_grasp.robot.observation_path_guard import segment_coefficients
        a=SimpleNamespace(positions=self.start[-2:],velocities=[0.,0.],accelerations=[0.,0.])
        b=SimpleNamespace(positions=self.final[-2:],velocities=[0.,0.],accelerations=[0.,0.])
        self.coefficients=segment_coefficients(a,b,cfg['closing_sec'],2)
        self.preparation_steps=math.floor(cfg['preparation_sec']/model.opt.timestep)
        self.closing_steps=math.floor(cfg['closing_sec']/model.opt.timestep)
        if not 0<self.closing_steps<=self.engine.MAX_DYNAMIC_LIFT_SAMPLES:
            raise ValueError('original closure sample budget exceeded')
        self.phase='initialized';self.velocity=np.zeros(6)
        self.palm=mj.mj_name2id(model,mj.mjtObj.mjOBJ_BODY,'Link6')
        self.reset_evidence()

    def reset_evidence(self):
        self.preclose_position=None;self.close_samples=0;self.preparation_samples=0
        self.first_contact=None;self.first_opposed=None;self.end_of_close=None;self.last_contact=None
        self.maximum_object_displacement_m=0.;self.contact_failure_code=None

    def command(self,seconds):
        if not math.isfinite(seconds) or seconds<0.:raise ValueError('invalid close phase time')
        from alicia_flexible_grasp.robot.observation_path_guard import _polynomial
        step=round(seconds/self.c['model'].opt.timestep)
        if step<self.preparation_steps:
            self.phase='close_support_preparation';return self.start.copy()
        elapsed=(step-self.preparation_steps)*self.c['model'].opt.timestep
        self.phase='finger_closing' if step<self.preparation_steps+self.closing_steps else 'contact_hold'
        target=self.final.copy()
        if self.phase=='finger_closing':target[-2:]=_polynomial(self.coefficients,elapsed/self.config['closing_sec'])
        return target

    def observe(self,measurement,data):
        pairs=measurement['contact_pairs'];engine=self.engine
        contacts=[engine.BodyContact(p['body1'],p['body2'],p['distance_m']) for p in pairs]
        classification=engine._classify_close_contacts(contacts,'Link7','Link8',object_body='diagnostic_target')
        axis=data.xmat[self.palm].reshape(3,3)[:,1];finger_contacts=[];forces={'left':0.,'right':0.}
        for p in pairs:
            if not p['target_finger']:continue
            finger='left' if 'Link7' in (p['body1'],p['body2']) else 'right'
            forces[finger]+=max(0.,p['normal_force_n'])
            finger_contacts.append(dict(finger=finger,position_base_m=p['position_m'],
                abs_normal_jaw_axis_cos=abs(float(np.dot(p['normal_contact_frame'],axis)))))
        opposed=bool(classification.two_sided and engine._has_opposed_finger_contact_pair(
            finger_contacts,measurement['target_position_m'],axis))
        detail=dict(**asdict(classification),geometrically_opposed=opposed,
            left_normal_force_n=forces['left'],right_normal_force_n=forces['right'],
            private_evaluation_only=True,phase=self.phase,simulation_time_sec=float(data.time))
        failure=None
        if classification.disallowed_collision:failure='MUJOCO_CLOSE_DISALLOWED_CONTACT'
        for p in pairs:
            if not p['target_support'] and not p['target_finger'] and p['body1']!=p['body2']:
                failure=failure or 'MUJOCO_CLOSE_ROBOT_COLLISION'
        if self.phase=='close_support_preparation':
            self.preparation_samples+=1
            if classification.left_contact or classification.right_contact:
                failure=failure or 'MUJOCO_CONTACT_BEFORE_CLOSE'
            if self.preparation_samples==self.preparation_steps:
                if not measurement['support_contact']:failure=failure or 'MUJOCO_CLOSE_NO_LOAD_BEARING_SUPPORT'
                self.preclose_position=np.array(measurement['target_position_m'])
        else:
            if self.preclose_position is None:failure=failure or 'MUJOCO_CLOSE_PREPARATION_MISSING'
            else:
                displacement=float(np.linalg.norm(np.asarray(measurement['target_position_m'])-self.preclose_position))
                detail['object_displacement_from_preclose_m']=displacement
                self.maximum_object_displacement_m=max(self.maximum_object_displacement_m,displacement)
                if classification.left_contact!=classification.right_contact and displacement>engine.MAX_SINGLE_FINGER_OBJECT_MOTION_M:
                    failure=failure or 'MUJOCO_CLOSE_SINGLE_FINGER_OBJECT_MOTION'
            if self.phase=='finger_closing':
                self.close_samples+=1
                if self.close_samples==self.closing_steps:
                    self.end_of_close=dict(detail)
                    if not opposed:failure=failure or 'MUJOCO_CONTACT_FAILED'
            elif not opposed:failure=failure or 'MUJOCO_CONTACT_LOST_DURING_HOLD'
        if (classification.left_contact or classification.right_contact) and self.first_contact is None:self.first_contact=dict(detail)
        if opposed and self.first_opposed is None:self.first_opposed=dict(detail)
        self.last_contact=detail;measurement['close_contact_evidence']=detail
        if failure:self.contact_failure_code=failure
        return failure

    def status(self,phase=None):
        phase=phase or self.phase
        return dict(kind=self.config['kind'],current_phase=phase,autonomous_grasp_started=False,
            summary='真实闭合接触与保持测试；接触结果尚需读取，完整自主任务未验收',
            stages=[dict(id='descent',label='开夹与下降物理运动',status='completed'),
                    dict(id='close',label='闭合／相向接触／保持',status='running' if phase!='finished' else 'stopped'),
                    dict(id='lift',label='抬升',status='not_started')],
            blockers=['完整任务状态机未贯通；虚拟驱动尚未实机校准'])

    def evaluate(self,measurement,termination,simulated):
        qualified=bool(termination=='completed' and self.end_of_close and self.end_of_close['geometrically_opposed']
            and self.last_contact['geometrically_opposed'] and not self.contact_failure_code
            and simulated+1e-9>=self.config['required_sim_sec'])
        return dict(passed=qualified,termination=termination,contact_close_success=qualified,
            source_close_predicate_reached=self.end_of_close is not None,preparation_samples=self.preparation_samples,
            close_samples=self.close_samples,first_contact=self.first_contact,first_opposed_contact=self.first_opposed,
            end_of_close=self.end_of_close,final_contact=self.last_contact,
            max_object_displacement_from_preclose_m=self.maximum_object_displacement_m,
            source_single_finger_displacement_limit_m=self.engine.MAX_SINGLE_FINGER_OBJECT_MOTION_M,
            failure_code=self.contact_failure_code or (termination if termination!='completed' else None),
            physical_contact_evaluation_only=True,lift_tested=False,lift_success=None,
            full_task_trials=0,grasp_success=None,execution_authorized=False)


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--geometry-proof',type=Path,required=True)
    args=parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX')!='1':raise RuntimeError('kernel isolation required')
    prepare(args.geometry_proof,Path(os.environ['SIMULATION_VALIDATION_OUTPUT']))


if __name__=='__main__':main()
