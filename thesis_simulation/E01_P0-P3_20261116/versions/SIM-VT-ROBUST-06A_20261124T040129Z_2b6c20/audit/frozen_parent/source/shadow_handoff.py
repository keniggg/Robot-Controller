"""No actuator writer. Prepared work contains no command values and has no authority by itself."""
import threading
class ShadowHandoff:
    """A two-stage producer for checking the native proposal/commit race in software.

    The eight-axis owner is the only linearization point. No output queue can
    replay the returned receipt to a controller. A future native writer needs
    its own admission and the same critical section as final validation.
    """
    def __init__(self,owner):
        self._owner=owner
        self._lock=threading.Lock()
        self._pending=None
    def prepare(self,clock,identities):
        with self._lock:
            if self._pending is not None:raise ValueError('one pending proposal maximum')
            lease=self._owner.lease()
            if lease is None:return None
            token=object()
            self._pending=(token,lease,clock,dict(identities))
            return token
    def commit_to_owner_log(self,token,clock,identities):
        with self._lock:
            if self._pending is None or token is not self._pending[0]:
                return dict(action='BLOCKED',reason='foreign_or_consumed_ticket')
            _,lease,intended,original=self._pending
            self._pending=None
            if (clock.step,clock.sim_ns)!=(intended.step,intended.sim_ns) or clock.wall_ns<intended.wall_ns or identities!=original:
                return dict(action='BLOCKED',reason='superseded_stamp_or_identity')
            return self._owner.advance(lease,clock,identities)
