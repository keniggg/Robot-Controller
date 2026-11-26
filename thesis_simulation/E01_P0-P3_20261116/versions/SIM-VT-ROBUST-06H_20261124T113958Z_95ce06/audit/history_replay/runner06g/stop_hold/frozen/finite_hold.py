"""Research-only diagnostic consumer of the original eight-axis reference owner's events.
This module has no writer. Source-step feedback and terminal membership are inputs.
"""
from collections import deque
from math import isfinite
from types import MappingProxyType

class DiagnosticHold:
    def __init__(self, policy, identities, freeze, q0, limits):
        self.policy=policy
        self.ids=MappingProxyType(dict(identities))
        self.limits=tuple(tuple(x) for x in limits)
        self.origin=self.last=freeze
        self.history=deque(maxlen=1+policy['dwell_ns']//policy['dt_ns'])
        self.history.append(tuple(q0))
        self.arm_quiet=self.finger_quiet=0
        self.arm_dwell=self.finger_dwell=None
        self.start=self.end=self.fault=None
        self.hold_min=self.hold_max=None
        self.last_q=tuple(q0)
        self.peak_drift=[0.]*8
    def reject(self, reason):
        if self.fault is None:self.fault=reason
        return 'BLOCKED'
    def sample(self,step,x,owner_event,identity,*,frame_step,current_step,fcl_valid):
        if self.fault:return 'BLOCKED'
        if identity!=self.ids:return self.reject('source_identity_changed')
        if not fcl_valid:return self.reject('collision_certificate_unavailable')
        if step!=self.last+1 or frame_step!=step or current_step!=step:
            return self.reject('stale_skipped_or_future_feedback')
        if not owner_event['stop_latched'] or owner_event['state']=='FAULT':
            return self.reject('owner_'+str(owner_event.get('reason','unlatched')))
        q=tuple(x[:8]);v=tuple(x[8:16])
        if len(x)!=24 or not all(isfinite(float(a)) for a in x):return self.reject('nonfinite_feedback_or_warmstart')
        if any(not (lo<=y<=hi) for y,(lo,hi) in zip(q,self.limits)):return self.reject('left_geometry_domain')
        p=self.policy
        if abs(q[6]+q[7])>p['coupling_residual_m']:return self.reject('coupling_residual')
        dt=p['dt_ns']*1e-9
        difference=tuple((a-b)/dt for a,b in zip(q,self.last_q))
        self.history.append(q)
        arm=all(abs(values[j])<=p['arm_speed_rad_s'][j] for values in (v,difference) for j in range(6))
        finger=all(abs(values[6+j])<=p['finger_speed_m_s'][j] for values in (v,difference) for j in (0,1))
        for values in (v,difference):
            l,r=values[6:]
            finger=finger and abs(l+r)*.5<=p['common_speed_m_s'] and abs(r-l)*.5<=p['differential_speed_m_s'] and abs(r-l)<=p['relative_slider_speed_m_s']
        self.arm_quiet=(self.arm_quiet+1) if arm else 0
        self.finger_quiet=(self.finger_quiet+1) if finger else 0
        self.last,self.last_q=step,q
        n=p['dwell_ns']//p['dt_ns']
        maxdrift=p['maximum_drift_by_axis']
        if not arm:self.arm_dwell=None
        if not finger:self.finger_dwell=None
        if self.arm_dwell is None and self.arm_quiet>=n:
            if all(max(r[j] for r in self.history)-min(r[j] for r in self.history)<=maxdrift[j] for j in range(6)):
                self.arm_dwell=step
        if self.finger_dwell is None and self.finger_quiet>=n:
            if all(max(r[j] for r in self.history)-min(r[j] for r in self.history)<=maxdrift[j] for j in [6,7]):
                self.finger_dwell=step
        if self.start is None and self.arm_dwell is not None and self.finger_dwell is not None and owner_event['state']=='HOLDING':
            self.start=step
            self.hold_min=list(q);self.hold_max=list(q)
        if self.start is None:return 'DWELL'
        if not (arm and finger):return self.reject('motion_during_hold')
        for j in range(8):
            self.hold_min[j]=min(self.hold_min[j],q[j])
            self.hold_max[j]=max(self.hold_max[j],q[j])
            self.peak_drift[j]=self.hold_max[j]-self.hold_min[j]
        if any(d>cap for d,cap in zip(self.peak_drift,maxdrift)):return self.reject('hold_span_exceeded')
        if self.end is None and (step-self.start)*p['dt_ns']>=p['additional_hold_ns']:
            self.end=step
        return 'DIAGNOSTIC_ALL_SETTLED' if self.end is not None else 'HOLDING'

def terminal_window(membership,first_hold,origin,hold_length,drifts,limits):
    """Find a contiguous terminal HOLD interval; retain geometry and eight-axis drift requirements."""
    if first_hold is None:return None
    for start in range(first_hold,len(membership)-hold_length):
        end=start+hold_length
        if membership[start:end+1].all():
            span=drifts[start:end+1].max(axis=0)-drifts[start:end+1].min(axis=0)
            if (span<=limits).all():
                return start,end,span
    return None
