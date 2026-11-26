"""Causal research records and phase-local command selection for the carton pilot."""
import hashlib
from io import BytesIO
import json
import math
from pathlib import Path
import time

from .evidence import reference, sha256_file, write_new
from .research_control_handoff import SUPPORT, STILL, b64_equal, crop, need


TOUCH_PHASES = ('finite_closure', 'post_stop_observe')
VISION_METHODS = ('V1','V2')


def configure(root, identity):
    path=(root/identity['path']).resolve(strict=True)
    need(root in path.parents and sha256_file(path)==identity['sha256'],'CONTACT_BOUND_FILE_IDENTITY')
    return json.loads(path.read_bytes())


def evaluate_arrival(np, data, qa, va, mj, model, closure, row, arm):
    limits=closure['arrival']
    error=float(np.max(np.abs(data.qpos[qa][:6]-arm)))
    speed=float(np.max(np.abs(data.qvel[va][:6])))
    finger_speed=float(np.max(np.abs(data.qvel[va][-2:])))
    target=mj.mj_name2id(model,mj.mjtObj.mjOBJ_GEOM,'target_obb')
    ids=[g for g in range(model.ngeom) if
         mj.mj_id2name(model,mj.mjtObj.mjOBJ_BODY,int(model.geom_bodyid[g])) in ('Link7','Link8') and
         (model.geom_contype[g] or model.geom_conaffinity[g])]
    need(len(ids)==2 and target>=0,'CONTACT_ARRIVAL_COMPILED_GEOM_IDS')
    distances={str(g):float(mj.mj_geomDistance(model,data,g,target,.2,None)) for g in ids}
    no_touch=not row['actual_robot_target_contact'] and not row['forbidden_non_support_pairs']
    checks=dict(
        physical_approach_invariants=row['runtime_guard_status']=='PASS' and row['active_support'] and no_touch,
        six_axis_reference_exact=b64_equal(np, data.ctrl[:6],arm),
        stationary_arm=speed<=limits['max_arm_velocity_rad_s']<=STILL['arm_speed_rad_s'],
        stationary_fingers=finger_speed<=limits['max_finger_velocity_m_s']<=STILL['finger_speed_m_s'],
        settled_pose_inside_admitted_error=error<=limits['max_arm_error_rad'],
        geom_distance_diagnostic_finite=all(math.isfinite(d) for d in distances.values()))
    # The GJK values can be negative for separated mesh pairs, as established
    # in the sealed static audit. Arrival permission also requires the exact
    # open contact list and the phase-scoped private closure witness.
    return dict(status='PASS' if all(checks.values()) else 'BLOCKED',checks=checks,
        arm_tracking_error_rad=error,max_arm_velocity_rad_s=speed,max_finger_velocity_m_s=finger_speed,
        actual_pad_target_geom_distance_m=distances,
        measured_arm_rad=crop(data.qpos[qa][:6]),actual_open_finger_reference_m=crop(data.ctrl[-2:]),
        actual_open_finger_qpos_m=crop(data.qpos[qa][-2:]), source_step=row['source_step'],
        simulation_time_s=float(data.time), limits=limits)


class ContactRuntime:
    def __init__(self,out,root,run_id,mj,np,model,data,policy,closure,source,cap,qa,va,qbounds,bounds,source_ctrl):
        from .research_carton_contact_regions import CartonContactGuard
        from .research_contact_tactile import ContactStop, ContactTactile
        self.root, self.out, self.mj, self.np, self.model, self.data = root,out,mj,np,model,data
        self.run_id=run_id
        self.cap, self.qa, self.va = cap,qa,va
        self.policy, self.closure, self.source = policy,closure,source
        self.source_ctrl=source_ctrl
        self.guard = CartonContactGuard(mj,np,model,configure(root,policy['contact_regions']),source)
        self.contact_limits=configure(root,policy['contact_limits'])
        self.tactile=ContactTactile(out/'tactile',root.parent,run_id,run_id,policy['model']['sha256'],
            policy['source_step'],policy['initial_simulation_time_s'],qbounds.tolist(),bounds.tolist())
        self.stop_factory=ContactStop
        self.stop=None
        self.last_applied=source_ctrl.copy()
        self.vision={m:None for m in VISION_METHODS}
        self.arrival=None
        self.contact=None
        self.decision_index=0
        self.close_call_count=0
        self.first_after_arrival_step=None
        self.end_reason=None
        self.last_row=None
        self.reached_max_close=False
        self.finished_before_write=False
        decision_folder=out/'decisions'
        decision_folder.mkdir(exist_ok=True)
        self.log=(decision_folder/'coobservation_candidate.jsonl').open('x',encoding='utf-8',buffering=1)

    @property
    def latched(self):
        return bool(self.stop is not None and self.stop.latched)

    @property
    def done(self):
        return bool(self.end_reason or (self.stop is not None and self.stop.done))

    def preflight(self):
        self.tactile.reset()
        details=self.tactile.preflight()
        need(details is not False and self.stop is None and not any(self.vision.values()),
             'CONTACT_TACTILE_OR_STOP_PRECHECK_FAILED')
        return dict(status='TACTILE_AND_STOP_INTERFACES_READY',receipt=details,
            controller_active=False,visual_tactile_truth_input=False,source_step=self.policy['source_step'])

    def classify(self,data,phase):
        return self.guard.classify(data,phase)

    def support_failure(self,row,data,nom,nomq,angle,contact_phase):
        result=self.cap.static_failure(row,data,support_required=True)
        if result:
            return result
        if not contact_phase and (row['position_displacement_m']>SUPPORT['travel_m'] or
              row['orientation_displacement_rad']>SUPPORT['orientation_rad'] or
              abs(float(data.xpos[self.cap.body,2]-nom[2]))>self.cap.limits['vertical_m'] or
              angle(self.np,nomq,data.xquat[self.cap.body])>self.cap.limits['orientation_rad']):
            return 'OBS_TARGET_SETTLED_DRIFT_GUARD'
        if contact_phase:
            if row['horizontal_displacement_m']>self.contact_limits['target_horizontal_displacement_max_m']:
                return 'CONTACT_TARGET_HORIZONTAL_DISPLACEMENT'
            if float(self.cap._corners(data)[:,2].min()) - self.cap.top > self.contact_limits['target_bottom_clearance_max_m']:
                return 'CONTACT_TARGET_LEFT_SUPPORT'
        return None

    def arrived(self, receipt, applied, step, now):
        need(self.arrival is None,'CONTACT_DUPLICATE_ARRIVAL')
        self.arrival=dict(**receipt,actual_control_reference=crop(applied),monotonic_ns=time.monotonic_ns())
        write_new(self.out/'arrived_guard.json',self.arrival)
        need(receipt['status']=='PASS','CONTACT_ARRIVAL_BLOCKED')
        from .research_carton_contact_regions import preview_live_closure
        witness=preview_live_closure(self.guard,self.data,self.closure)
        write_new(self.out/'arrived_closure_geometry.json',witness)
        need(witness['status']=='PASS','CONTACT_ARRIVAL_CLOSURE_GEOMETRY_BLOCKED')
        self.last_applied=applied.copy()
        self.first_after_arrival_step=step
        terminal=crop(applied)
        gap=float(self.closure['minimum_commanded_opening_m'])
        terminal[-2:]=[-gap/2.,gap/2.]
        self.final_reference=self.np.array(terminal,dtype=self.np.float64)
        self.stop=self.stop_factory(self.out/'decisions',self.run_id,self.run_id,'finite_carton_closure',
                           crop(applied),terminal,step,now,self.policy['budget']['closing_steps'],
                           rate_per_side_m_s=self.closure['closure_opening_speed_m_s']/2.)

    def select(self, arm, previous, step, now):
        need(self.stop is not None and b64_equal(self.np,previous,self.last_applied),'CONTACT_COMMAND_DISCONTINUITY')
        local=step-self.first_after_arrival_step
        length=self.policy['budget']['closing_steps']
        if local>=length and not self.latched:
            self.finished_before_write=True
            self.end_reason='CONTACT_FINITE_CLOSURE_BUDGET_NO_CONFIRMED_CONTACT'
            return previous
        rate=self.closure['closure_opening_speed_m_s']
        opening=max(float(self.closure['minimum_commanded_opening_m']),
                    float(self.source_ctrl[-1]-self.source_ctrl[-2])-rate*.002*max(0,local))
        message=self.tactile.current(step,now)
        if self.stop.done:
            self.finished_before_write=True
            return previous
        if not message['usable'] and local==0:
            self.stop.observe(step,now,message)
            self.finished_before_write=True
            return previous
        decision=self.stop.select(lambda:[*crop(arm),-opening/2.,opening/2.],crop(previous),step,now,message)
        values=self.np.asarray(decision,dtype=self.np.float64)
        dt=self.policy['budget']['dt_s']
        need(values.shape==(8,) and all(self.np.isfinite(values)) and
             b64_equal(self.np,values[:6],arm) and 0<=values[-1]-values[-2]<=.05+1e-12 and
             max(abs(values[-2:]-previous[-2:]))<=rate*dt/2.+1e-12,
             'CONTACT_PHASE_COMMAND_RANGE_OR_RATE')
        return values

    def written(self,values,step,now):
        self.stop.written(crop(values),step,now)
        self.last_applied=values.copy()
        self.close_call_count+=1

    def consume_visual(self, frame, tracker_rows):
        by_method={r['method']:r for r in tracker_rows[-2:] if r['frame_uid']==frame['frame_uid']}
        need(tuple(by_method)==VISION_METHODS and frame['consumer_completed'],'CONTACT_VISUAL_CURRENT_ROWS_MISSING')
        for method, row in by_method.items():
            available=(row['q1_state']=='VALID' and row['visual_valid'] and row['is_new_observation']
                       and row['mask'] is not None and row['evidence_source_step']==frame['source_step']
                       and row['evidence_delivery_step']==frame['delivery_step'] and
                       row['last_detector_frame_id'] is not None)
            self.vision[method]=dict(frame_uid=frame['frame_uid'],frame_id=frame['frame_id'],
                source_step=frame['source_step'],sample_sim_s=frame['source_time_s'],delivery_step=frame['delivery_step'],
                delivery_sim_s=frame['delivery_time_s'],used_ns=frame['used_ns'],
                processing_completed_ns=frame['processing_completed_ns'],q1_state=row['q1_state'],
                q1_reason=row['q1_reason'],evidence_kind=row['evidence_kind'],available=bool(available),
                last_detector_frame_id=row['last_detector_frame_id'],
                last_detector_success_time_s=row['last_detector_success_time_s'])

    def accept_m3_result(self,frame,rows,masks):
        """Receive actual post-Q2 rasters. Only current, consumable M3 enters the cache."""
        need(tuple(r['method'] for r in rows)==VISION_METHODS and tuple(masks)==VISION_METHODS and
             frame['consumer_completed'],'CONTACT_M3_RESULT_RECEIPT_ROSTER')
        need(frame['publish_ns']<=frame['receive_ns']<=frame['consume_ns'] and
             frame['source_step']==frame['delivery_step'] and frame['source_time_s']==frame['delivery_time_s'],
             'CONTACT_M3_RESULT_NONCAUSAL')
        consumed={}
        for row in rows:
            method=row['method']
            mask=masks[method]
            available=(row['q1_state']=='VALID' and row['q2_state']=='VALID'
                       and row['visual_valid'] and row['is_new_observation']
                       and row['evidence_frame_id']==frame['frame_id']
                       and row['evidence_source_step']==frame['source_step']
                       and row['evidence_delivery_step']==frame['delivery_step']
                       and row['last_detector_frame_id'] is not None and row['available_mask'] is not None)
            need(row['frame_uid']==frame['frame_uid'] and bool(mask is not None)==available and
                 available==row['available_for_use'],'CONTACT_M3_RESULT_AVAILABILITY')
            taken=None
            if available:
                need(mask.ndim==2 and mask.dtype==self.np.bool_ and mask.shape==
                     (frame['camera_intrinsics']['height'],frame['camera_intrinsics']['width']),
                     'CONTACT_M3_RESULT_RASTER_FORMAT')
                buffer=BytesIO()
                self.np.save(buffer,mask,allow_pickle=False)
                taken=dict(sha256=hashlib.sha256(buffer.getbuffer()).hexdigest(),area_px=int(mask.sum()))
                need(all(taken[k]==row['available_mask'][k] for k in taken),'CONTACT_M3_RASTER_CONSUMPTION_HASH')
            consumed[method]=dict(available=available,consumed_mask=taken,q1_state=row['q1_state'],
                  q1_reason=row['q1_reason'],q2_state=row['q2_state'],q2_reason=row['q2_reason'],
                  evidence_kind=row['evidence_kind'],m3_update=row['m3_update'])
            if frame['sequence_phase']=='RUN':
                self.vision[method]=dict(**consumed[method],frame_uid=frame['frame_uid'],frame_id=frame['frame_id'],
                    source_step=frame['source_step'],sample_sim_s=frame['source_time_s'],delivery_step=frame['delivery_step'],
                    delivery_sim_s=frame['delivery_time_s'],used_ns=frame['consume_ns'],
                    processing_completed_ns=frame['Q2_end_ns'],publish_ns=frame['publish_ns'],receive_ns=frame['receive_ns'],
                    consume_ns=frame['consume_ns'],last_detector_frame_id=row['last_detector_frame_id'],
                    last_detector_success_time_s=row['last_detector_success_time_s'])
        return consumed

    def feedback_and_tactile(self,row):
        self.last_row=row
        now=row['simulation_time_s']
        step=row['source_step']
        qualified=[p for p in row['strict_pad_contacts'] if p['pad_region_qualified']]
        active=[p for p in qualified if p.get('active_force_contact')]
        if active and self.contact is None:
            self.contact={'source_step':step,'simulation_time_s':now,'monotonic_ns':time.monotonic_ns(),
                          'allowed_pad_contact_rows':active}
            write_new(self.out/'first_active_pad_contact.json',self.contact)
        measurement=dict(joint_qpos=row['robot_qpos'],joint_qvel=row['robot_qvel'],ctrl=row['ctrl'],
            aperture_m=row['opening_m'],contact_pairs=qualified)
        if step!=self.policy['source_step']:
            sensor_phase={'finite_closure':'limited_closure','post_stop_observe':'stopped_observation'}.get(row['phase'],row['phase'])
            self.tactile.after_step(step,now,sensor_phase,measurement)
        message=self.tactile.current(step,now)
        if self.stop is not None and self.close_call_count:
            self.stop.feedback(row['robot_qpos'],row['robot_qvel'],row['opening_m'],step,now)
            self.stop.observe(step,now,message)

    def after_step(self,row,observed):
        step,now=row['source_step'],row['simulation_time_s']
        message=self.tactile.current(step,now)
        visually={}
        for name, item in self.vision.items():
            if item is None:
                visually[name]=None
                continue
            age=now-item['sample_sim_s']
            t=item['delivery_sim_s']
            current=(item['available'] and 0.<=age<=self.policy['vision_diagnostic_max_age_s']+1e-12
                and item['sample_sim_s']<=t<=now and item['delivery_step']<=step)
            visually[name]=dict(**item,age_s=age,causally_available=bool(current))
        decision=dict(run_id=self.run_id,decision_index=self.decision_index,source_step=step,simulation_time_s=now,
            phase=row['phase'],monotonic_ns=time.monotonic_ns(),sensed_tactile=message,visual=visually,
            online_candidate_methods=[name for name,value in visually.items()
                if value and value['causally_available'] and message and message['usable'] and message['valid_nonzero']],
            no_truth_as_online_input=True)
        self.log.write(json.dumps(decision,allow_nan=False,separators=(',',':'))+'\n')
        self.decision_index+=1

    def termination_status(self):
        if self.end_reason:
            return self.end_reason
        if self.stop is not None and self.stop.done:
            return self.stop.termination_reason
        return 'CONTACT_CAPTURE_BUDGET_END'

    def summary(self):
        tactile=reference(self.out/'tactile/tactile_summary.json')
        stop=reference(self.out/'decisions/stop_summary.json') if self.stop is not None else None
        return dict(approach_arrival=self.arrival,first_active_pad_contact=self.contact,
                     decisions=self.decision_index,closure_control_writes=self.close_call_count,
                     hold_latched=self.latched,termination=self.termination_status(),
                     tactile=tactile,stop=stop)

    def close(self):
        self.log.close()
        method=getattr(self.tactile,'close',None)
        if method:
            method()
        if self.stop is not None:
            method=getattr(self.stop,'close',None)
            if method:
                method()
