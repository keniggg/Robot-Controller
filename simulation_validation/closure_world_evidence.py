"""World-owner contact checks. No measurement from here enters perception."""
from .closure_phase import loaded_opposed_contact


def contact_measurement(engine,measurement,jaw_axis):
    pairs=measurement['contact_pairs'];contacts=[];forces={'left':0.,'right':0.}
    body_contacts=[]
    for pair in pairs:
        body_contacts.append(engine.BodyContact(pair['body1'],pair['body2'],pair['distance_m']))
        for side,body in (('left','Link7'),('right','Link8')):
            if {pair['body1'],pair['body2']}!={'diagnostic_target',body}:continue
            direction=1. if pair['body2']=='diagnostic_target' else -1.
            normal=[direction*x for x in pair['normal_contact_frame']]
            force=max(0.,float(pair['normal_force_n']));forces[side]+=force
            contacts.append(dict(finger=side,position_base_m=pair['position_m'],normal_base=normal,
                normal_force_n=force,abs_normal_jaw_axis_cos=abs(sum(a*n for a,n in zip(jaw_axis,normal)))))
    classification=vars(engine._classify_close_contacts(body_contacts,'Link7','Link8',object_body='diagnostic_target')).copy()
    opposed=engine._has_opposed_finger_contact_pair(contacts,measurement['target_position_m'],jaw_axis)
    classification['two_sided']=bool(classification['two_sided'] and opposed)
    return dict(classification=classification,object_position_m=measurement['target_position_m'],
        gripper=dict(measured_inner_gap_m=measurement['aperture_m'],jaw_axis_base=list(map(float,jaw_axis)),
            left_object_normal_force_n=forces['left'],right_object_normal_force_n=forces['right'],
            finger_object_contacts=contacts))


class ClosureWorldChecks:
    def __init__(self,engine,np):
        self.engine=engine;self.np=np;self.preclose=None;self.last=None
        self.samples=0;self.closing_samples=0;self.maximum_single_finger_displacement=0.

    def observe(self,measurement,jaw_axis,phase):
        self.last=contact_measurement(self.engine,measurement,jaw_axis);self.samples+=1
        c=self.last['classification']
        if c['disallowed_collision']:return 'MUJOCO_COLLISION'
        for pair in measurement['contact_pairs']:
            bodies={pair['body1'],pair['body2']}
            if 'diagnostic_target' not in bodies and 'detected_support' not in bodies and len(bodies)>1:
                return 'MUJOCO_COLLISION'
        if phase=='LIFT_OBJECT':return 'SIMULATION_PHASE_LIFT_FORBIDDEN'
        if phase not in ('COMPLIANT_CLOSE','HOLDING'):
            if c['left_contact'] or c['right_contact']:return 'MUJOCO_CONTACT_BEFORE_CLOSING'
        else:
            point=self.np.asarray(self.last['object_position_m'])
            if self.preclose is None:self.preclose=point.copy()
            self.closing_samples+=1
            if c['left_contact']!=c['right_contact']:
                displacement=float(self.np.linalg.norm(point-self.preclose))
                self.maximum_single_finger_displacement=max(self.maximum_single_finger_displacement,displacement)
                if displacement>self.engine.MAX_SINGLE_FINGER_OBJECT_MOTION_M:
                    return 'MUJOCO_CONTACT_FAILED_SINGLE_FINGER_DISPLACEMENT'
        return None

    def result(self,endpoint,termination):
        failure=None
        try:
            if endpoint is None:raise ValueError('original task has not reached its closure endpoint')
            if termination!='SIMULATION_CLOSURE_ENDPOINT_REQUESTED':
                raise ValueError('physical run stopped at a different boundary')
            if self.closing_samples<=0:raise ValueError('no actual closing steps')
            loaded_opposed_contact(self.last)
        except (KeyError,TypeError,ValueError) as exc:failure=str(exc)
        return dict(kind='independent_world_closure_measurement',closure_component_verified=failure is None,
            failure=failure,endpoint_request=endpoint,final_contact=self.last,checked_steps=self.samples,
            closing_steps=self.closing_samples,maximum_single_finger_displacement_m=self.maximum_single_finger_displacement,
            simulation_phase_success=None,chain_acceptance='requires separate complete-chain evidence review',
            hardware_connected=False,real_tactile_claim=False,lift_tested=False,lift_success=None,full_task_success=None)
