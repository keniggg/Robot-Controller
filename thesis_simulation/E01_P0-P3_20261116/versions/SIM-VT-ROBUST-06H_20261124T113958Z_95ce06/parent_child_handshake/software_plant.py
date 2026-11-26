"""Test fixture. No MuJoCo, motion, hardware or dynamic library call."""
import struct
import time
from parent_child_handshake.wire import exact_expiry,before,now
from persistent_ledger.store import need
from one_shot_executor.substitute import Substitute


class SoftwarePlant(Substitute):
    def __init__(self,freeze,fault):
        super().__init__(freeze)
        self.inject=fault
        self.invalid=None

    def status(self):
        return dict(owner=self.invalid!='writer_lost',queue=int(self.invalid=='queue_added'),
                    stop=self.latched or self.invalid=='stop_preempts',entries=self.entries,returns=self.returns)

    def environment(self):
        env=super().environment()
        if self.invalid=='fp_changed': env['rounding']='changed'
        return env

    def fcl(self):
        result=super().fcl()
        if self.invalid=='fcl_changed': result['pairs'][0]['distance_m']+=.001
        return result

    def inject_final(self):
        self.invalid=self.inject
        if self.invalid=='state_changed':
            self.state=self.state[:-1]+bytes([self.state[-1]^1])

    def advance_fixture(self, report_entry, expires, deadline):
        need(not self.entries and not self.latched,'SECOND_STEP_FORBIDDEN')
        exact_expiry(expires,time.time_ns());before(deadline)
        self.entries+=1
        report_entry(now())
        state=list(struct.unpack('<108d',self.state))
        state[:25]=[.002]+self.config['q1']+self.config['v1']+self.config['warm1']
        self.state=struct.pack('<108d',*state)
        self.returns+=1

    def close(self):
        pass
