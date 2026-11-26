"""Causal, log-only reference supervisor. No control or plant module is imported."""
from dataclasses import dataclass, fields
from math import isfinite
from numbers import Real

ORDER=('Joint1','Joint2','Joint3','Joint4','Joint5','Joint6','left_finger','right_finger')
PRIORITY=('REJECT_INVALID','STOP','REJECT_COLLISION_RISK','REJECT_STALE','HOLD','UNKNOWN','ALLOW')

def number(x):
    return isinstance(x,Real) and not isinstance(x,bool) and isfinite(x)
def integer(x):return type(x) is int and x>=0
def vector(x,n):
    return isinstance(x,(tuple,list)) and len(x)==n and all(number(y) for y in x)
def sha(x):
    return isinstance(x,str) and len(x)==64 and all(c in '0123456789abcdef' for c in x)

@dataclass(frozen=True)
class Policy:
    path_sha256:str
    reference_count:int
    scenario:str
    step_ns:int
    arm_abs_rad:tuple=None
    finger_abs_m:tuple=None
    common_abs_m:float=None
    differential_abs_m:float=None
    clearance_budget_m:float=None
    vision_age_ns:int=None
    tactile_age_ns:int=None
    feedback_age_ns:int=None
    clearance_age_ns:int=None
    ack_wall_ns:int=None
    freeze_wall_ns:int=None
    settle_wall_ns:int=None
    velocity_band:tuple=None
    stop_dwell_sim_ns:int=None
    max_drift:tuple=None
    max_closing_m:float=None

    def __post_init__(self):
        if not sha(self.path_sha256) or not integer(self.reference_count) or self.reference_count<1 or not integer(self.step_ns) or self.step_ns<1:
            raise ValueError('invalid frozen path or clock specification')
        for key,n in [('arm_abs_rad',6),('finger_abs_m',2),('velocity_band',8),('max_drift',8)]:
            value=getattr(self,key)
            if value is not None and (not vector(value,n) or min(value)<0):raise ValueError(key)
        for f in fields(self):
            key=f.name; value=getattr(self,key)
            if value is None:continue
            if key.endswith('_ns') and not integer(value):raise ValueError(key)
            if key in ('clearance_budget_m','common_abs_m','differential_abs_m','max_closing_m') and (not number(value) or value<0):raise ValueError(key)

class Supervisor:
    """One instance per causal episode. A latched rejection requires a new reviewed episode."""
    def __init__(self,policy):
        self.policy=policy
        self.last=None
        self.first_denial=None
        self.request=None
        self.ack_wall=None
        self.freeze=None
        self.freeze_wall=None
        self.freeze_sim=None
        self.quiet_from=None
        self.stopped_at=None
        self.stopped_position=None
        self.max_index=-1
        self.last_feedback=None
        self.last_stop_feedback=None

    def evaluate(self,row):
        policy=self.policy
        issues=[]
        def flag(code,reason):
            if (code,reason) not in issues: issues.append((code,reason))
        sim=row.get('sim_ns');wall=row.get('wall_ns');step=row.get('step');ix=row.get('index')
        q=row.get('actual');u=row.get('reference');dq=row.get('velocity')
        sequence=row.get('clock_id')
        stamps_ok=all(integer(t) for t in (sim,wall,step))
        if not stamps_ok or not isinstance(sequence,str) or not sequence:
            flag('REJECT_INVALID','INVALID_DECISION_CLOCK')
        elif self.last:
            a,b,n,domain=self.last
            if domain!=sequence or step!=n+1 or sim-a!=policy.step_ns or wall<b:
                flag('REJECT_STALE','CLOCK_DISCONTINUITY')
        if not sha(row.get('path_hash')):flag('UNKNOWN','PATH_ID_UNAVAILABLE')
        elif row['path_hash']!=policy.path_sha256:flag('REJECT_INVALID','PATH_HASH_MISMATCH')
        if ix is None:flag('UNKNOWN','PATH_INDEX_UNOBSERVED')
        elif not integer(ix) or ix>=policy.reference_count:flag('REJECT_INVALID','PATH_INDEX_INVALID')
        elif not self.request and self.max_index>=0 and not self.max_index<=ix<=self.max_index+1:flag('REJECT_INVALID','PATH_INDEX_DISCONTINUITY')
        order=row.get('axis_order')
        if order is None:flag('UNKNOWN','AXIS_IDENTITY_UNAVAILABLE')
        elif not isinstance(order,(list,tuple)) or tuple(order)!=ORDER:flag('REJECT_INVALID','AXIS_FINGER_ORDER_MISMATCH')
        if row.get('finger_reference_matches') is None:flag('UNKNOWN','FINGER_REFERENCE_UNVERIFIED')
        elif row.get('finger_reference_matches') is not True:flag('REJECT_INVALID','FINGER_REFERENCE_MISMATCH')
        control=row.get('controller')
        if control is None:flag('UNKNOWN','CONTROLLER_STATE_UNOBSERVED')
        elif control not in ('RUNNING','HOLDING','STOPPING','STOPPED'):flag('REJECT_INVALID','CONTROLLER_STATE_INVALID')
        elif control!='RUNNING' and not (self.request or row.get('stop_request_id')):flag('HOLD','CONTROLLER_NOT_RUNNING')
        for key,value in [('actual',q),('reference',u),('velocity',dq)]:
            if value is None: flag('REJECT_STALE' if key=='actual' else 'UNKNOWN','FEEDBACK_MISSING' if key=='actual' else key.upper()+'_MISSING')
            elif not vector(value,8):flag('REJECT_INVALID',key.upper()+'_INVALID_8AXIS')
        for f in fields(policy):
            if getattr(policy,f.name) is None:flag('UNKNOWN','UNFROZEN_'+f.name.upper())
        sim_available=integer(sim)
        for key,limit in [('vision',policy.vision_age_ns),('tactile',policy.tactile_age_ns),('feedback',policy.feedback_age_ns),('clearance',policy.clearance_age_ns)]:
            stamp=row.get(key+'_stamp')
            if stamp is None:
                flag('REJECT_STALE' if key=='feedback' else 'UNKNOWN',key.upper()+'_NO_DELIVERY');continue
            if not isinstance(stamp,dict) or stamp.get('clock_id')!=sequence or not all(integer(stamp.get(k)) for k in ('sample_ns','delivered_ns')):
                flag('REJECT_INVALID',key.upper()+'_CLOCK_DOMAIN_OR_STAMP');continue
            sample,delivery=stamp['sample_ns'],stamp['delivered_ns']
            if not sim_available or not sample<=delivery<=sim:
                flag('REJECT_INVALID',key.upper()+'_NONCAUSAL');continue
            if key=='feedback' and self.last_feedback is not None and sample<self.last_feedback:flag('REJECT_STALE','OUT_OF_ORDER_FEEDBACK')
            if key=='feedback':self.last_feedback=sample
            if limit is not None and sim-sample>limit:flag('REJECT_STALE',key.upper()+'_STALE')
        for key in ['vision','tactile']:
            quality=row.get(key+'_state')
            if quality is None or quality=='UNKNOWN':flag('UNKNOWN',key.upper()+'_QUALITY_UNKNOWN')
            elif quality!='VALID':flag('HOLD',key.upper()+'_UNUSABLE')
        clear=row.get('clearance_m')
        if clear is None:flag('UNKNOWN','CLEARANCE_UNOBSERVED')
        elif not number(clear):flag('REJECT_INVALID','CLEARANCE_INVALID')
        elif clear<=0 or (policy.clearance_budget_m is not None and clear<=policy.clearance_budget_m):flag('REJECT_COLLISION_RISK','CLEARANCE_INSUFFICIENT')
        if vector(q,8) and vector(u,8):
            err=[a-b for a,b in zip(q,u)]
            if policy.arm_abs_rad is not None:
                for i,bound in enumerate(policy.arm_abs_rad):
                    if abs(err[i])>bound:flag('STOP','JOINT%d_ERROR'%(i+1))
            if policy.finger_abs_m is not None:
                for k,idx in [('LEFT',0),('RIGHT',1)]:
                    if abs(err[6+idx])>policy.finger_abs_m[idx]:flag('STOP',k+'_FINGER_ERROR')
            cm=(err[6]+err[7])/2; df=(err[7]-err[6])/2
            if policy.common_abs_m is not None and abs(cm)>policy.common_abs_m:flag('STOP','FINGER_COMMON_DRIFT')
            if policy.differential_abs_m is not None and abs(df)>policy.differential_abs_m:flag('STOP','FINGER_DIFFERENTIAL_DRIFT')
        else:cm=df=None
        request=row.get('stop_request_id')
        if request is not None and (not isinstance(request,str) or not request):flag('REJECT_INVALID','STOP_REQUEST_ID_INVALID')
        elif request and self.request and request!=self.request['id']:flag('REJECT_INVALID','STOP_EPOCH_CHANGED')
        elif request and self.request is None and stamps_ok:
            self.request=dict(id=request,wall=wall,sim=sim)
        if self.request and stamps_ok:
            valid_clock=not any(code in ('REJECT_INVALID','REJECT_STALE') and (reason.startswith(('FEEDBACK','ACTUAL','VELOCITY','AXIS','FINGER_REFERENCE','PATH_')) or reason in ('CLOCK_DISCONTINUITY','OUT_OF_ORDER_FEEDBACK','INVALID_DECISION_CLOCK')) for code,reason in issues)
            # A stop receipt describes eight named axes of one bound reference trajectory.
            bound_feedback=(tuple(order)==ORDER if isinstance(order,(list,tuple)) else False)
            bound_feedback=(bound_feedback and row.get('finger_reference_matches') is True
                            and row.get('path_hash')==policy.path_sha256 and integer(ix) and ix<policy.reference_count
                            and control in ('RUNNING','HOLDING','STOPPING','STOPPED'))
            if not bound_feedback:
                self.quiet_from=None
                flag('UNKNOWN','STOP_AXIS_OR_TRAJECTORY_UNBOUND')
            else:
                self._check_stop(row,flag,valid_clock)
        elif (row.get('ack_id') is not None or row.get('frozen_id') is not None):
            flag('REJECT_INVALID','STOP_ACK_OR_FREEZE_WITHOUT_REQUEST')
        # STOP here is a proposed log event. Only an observed T1 starts the physical-response clock.
        if issues and self.first_denial is None:
            self.first_denial={'step':step,'sim_ns':sim,'wall_ns':wall,'reason':issues[0][1]}
        if self.first_denial and not issues:flag('HOLD','PREVIOUS_DENIAL_LATCHED')
        if stamps_ok:self.last=(sim,wall,step,sequence)
        if integer(ix):self.max_index=max(ix,self.max_index)
        status=next((c for c in PRIORITY if any(v==c for v,why in issues)),'ALLOW')
        return {'decision':status,'reasons':[why for c,why in issues],'unknown':any(c=='UNKNOWN' for c,_ in issues),'sim_ns':sim,'wall_ns':wall,'step':step,'clock_id':sequence,'index':ix,'common_error_m':cm,'differential_error_m':df,'latched_since':self.first_denial,'observed_ack_wall_ns':self.ack_wall,'observed_freeze_wall_ns':self.freeze_wall,'confirmed_quiet_feedback_sim_ns':self.stopped_at,'stop_epoch':self.request['id'] if self.request else None,'actuator_dispatch':False,'physical_motion_permission':False}

    def _check_stop(self,r,flag,valid_clock):
        p=self.policy;wall=r['wall_ns'];sim=r['sim_ns'];ix=r.get('index')
        req=self.request; ack=r.get('ack_id');frozen=r.get('frozen_id')
        if not valid_clock:
            self.quiet_from=None;flag('UNKNOWN','STOP_TIMING_OR_FEEDBACK_UNTRUSTED');return
        if ack is not None:
            if ack!=req['id']:flag('REJECT_INVALID','WRONG_STOP_ACK_ID')
            elif self.ack_wall is None:
                self.ack_wall=wall
                if p.ack_wall_ns is not None and wall-req['wall']>p.ack_wall_ns:flag('STOP','ACK_LATE')
        if self.ack_wall is None:
            flag('STOP','ACK_TIMEOUT' if p.ack_wall_ns is not None and wall-req['wall']>p.ack_wall_ns else 'AWAITING_ACK')
        if frozen is not None:
            if frozen!=req['id'] or self.ack_wall is None:flag('REJECT_INVALID','UNBOUND_REFERENCE_FREEZE')
            elif (not vector(r.get('latched_reference'),8) or not vector(r.get('reference'),8) or tuple(r['latched_reference'])!=tuple(r['reference']) or r.get('latched_index')!=ix):flag('REJECT_INVALID','UNVERIFIED_FROZEN_EIGHT_AXIS_REFERENCE')
            elif self.freeze is None and integer(ix):
                self.freeze=(tuple(r['reference']),ix);self.freeze_wall=wall;self.freeze_sim=sim
                if p.freeze_wall_ns is not None and wall-self.ack_wall>p.freeze_wall_ns:flag('STOP','REFERENCE_FREEZE_LATE')
        if self.ack_wall is not None and self.freeze is None:
            flag('STOP','REFERENCE_NOT_FROZEN' if p.freeze_wall_ns is not None and wall-self.ack_wall>p.freeze_wall_ns else 'AWAITING_REFERENCE_FREEZE')
        if self.freeze is None:return
        if r.get('feedback_stamp') is None or r['feedback_stamp'].get('sample_ns',0)<self.freeze_sim:
            self.quiet_from=None
            flag('UNKNOWN','NO_POST_REQUEST_FEEDBACK');return
        target,at=self.freeze
        if not vector(r.get('reference'),8) or tuple(r['reference'])!=target or ix!=at:flag('STOP','REFERENCE_OR_TRAJECTORY_ADVANCED_AFTER_FREEZE')
        q=r.get('actual');dq=r.get('velocity')
        if not vector(q,8) or not vector(dq,8) or p.velocity_band is None or p.stop_dwell_sim_ns is None:
            self.quiet_from=None;flag('UNKNOWN','STOP_FEEDBACK_OR_BAND_UNVERIFIED');return
        if 'gap_at_freeze' not in req:req['gap_at_freeze']=q[7]-q[6]
        gap=q[7]-q[6]
        if p.max_closing_m is not None and req['gap_at_freeze']-gap>p.max_closing_m:flag('STOP','FINGERS_CONTINUED_CLOSING')
        sample=r['feedback_stamp']['sample_ns']
        if self.last_stop_feedback is not None and sample<=self.last_stop_feedback:
            flag('STOP','WAITING_FOR_NEW_STOP_FEEDBACK');return
        if self.last_stop_feedback is not None and sample-self.last_stop_feedback!=p.step_ns:
            self.quiet_from=None
            flag('UNKNOWN','STOP_DWELL_FEEDBACK_GAP')
        self.last_stop_feedback=sample
        quiet=all(abs(a)<=v for a,v in zip(dq,p.velocity_band))
        if quiet:
            if self.quiet_from is None:self.quiet_from=sample
            if self.stopped_at is None and sample-self.quiet_from>=p.stop_dwell_sim_ns:
                self.stopped_at=sample;self.stopped_position=tuple(q)
        else:self.quiet_from=None
        if self.stopped_at is None:
            flag('STOP','MOTION_AFTER_FREEZE_TIMEOUT' if p.settle_wall_ns is not None and wall-self.freeze_wall>p.settle_wall_ns else 'WAITING_FOR_EIGHT_AXIS_STOP')
        else:
            if not quiet:flag('STOP','VELOCITY_AFTER_STOP')
            if p.max_drift is not None and any(abs(a-b)>bound for a,b,bound in zip(q,self.stopped_position,p.max_drift)):flag('STOP','POST_STOP_DRIFT')
            flag('HOLD','STOP_LATCHED_HOLD')
