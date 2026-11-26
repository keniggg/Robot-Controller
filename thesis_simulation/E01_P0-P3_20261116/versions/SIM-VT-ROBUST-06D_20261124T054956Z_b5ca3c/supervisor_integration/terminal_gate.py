"""Evidence-bound terminal gate for finite offline replay. No transport or live controller."""
import hashlib
from types import MappingProxyType
import numpy as np

class SourceBoundTerminal:
    def __init__(self, certificate_hash, membership_hash, frozen_identities, invariant_proved, membership):
        expected=frozen_identities
        if expected.get('terminal_certificate_hash')!=certificate_hash or expected.get('terminal_membership_hash')!=membership_hash:
            raise ValueError('terminal source mismatch')
        if type(invariant_proved) is not bool or membership.ndim!=2 or membership.dtype!=np.bool_:
            raise ValueError('invalid terminal metadata')
        self.expected=MappingProxyType(dict(expected))
        self.members=membership.copy()
        self.members.setflags(write=False)
        # This object reads point witnesses only. A caller-provided Boolean can never prove all-set invariance.
        self.invariant=invariant_proved
        self.fault=None
    def reject(self,reason):
        if self.fault is None:self.fault=reason
        return dict(status='BLOCKED',reason=self.fault,complete=False)
    def verify_frame(self,row,offset,received_state,archived_state,identities,source_step,decision_step,fcl):
        if self.fault:return self.reject(self.fault)
        if identities!=self.expected:return self.reject('identity_mismatch')
        if source_step!=decision_step or source_step!=row+offset:return self.reject('frame_association')
        if not 0<=row<self.members.shape[0] or not 0<=offset<self.members.shape[1]:return self.reject('uncertified_boundary')
        if fcl!=self.expected['continuous_certificate_hash']:return self.reject('missing_fcl_coverage')
        x=np.asarray(received_state)
        y=np.asarray(archived_state)
        if x.shape!=(24,) or y.shape!=(24,) or x.dtype!=np.float64 or y.dtype!=np.float64 or not np.isfinite(x).all() or x.tobytes()!=y.tobytes():
            return self.reject('unverified_q_v_or_warmstart')
        return dict(status='IN' if self.members[row,offset] else 'OUT',reason=None,complete=False)
    def finish(self,finite_kinematic_hold,continuous_in_set_hold,owner_latched,old_ticket_revoked):
        if self.fault:return self.reject(self.fault)
        if finite_kinematic_hold is not True or owner_latched is not True or old_ticket_revoked is not True:
            return self.reject('incomplete_eight_axis_hold')
        if continuous_in_set_hold is not True:return self.reject('finite_terminal_hold_missing')
        if not self.invariant:return self.reject('nonlinear_invariance_unproven')
        return self.reject('standalone_whole_set_checker_required')
