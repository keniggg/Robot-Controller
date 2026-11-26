"""Test-only byte-vector plant, no dynamic library, controller, transport, or simulator."""
from copy import deepcopy
from pathlib import Path
import struct
from authorization.ticket import TEST_DOMAIN, require, sha
from one_shot_executor.transaction import STATE


class Substitute:
    def __init__(self, frozen, fault=None):
        self.config=frozen
        self.fault=fault
        self.state=None
        self.entries=0
        self.returns=0
        self.latched=False
        self.queue=[]
        self.stop_requests=0

    def identity(self):
        result=self.config['identities'].copy()
        if self.fault=='reported_model':
            result['model_hash']='f'*64
        return result

    def restore(self,data):
        require(self.state is None,'SECOND_RESTORE')
        self.state=bytes(data)
        if self.fault=='wrong_state':
            self.state=self.state[:-1]+b'\x01'

    def snapshot(self):
        return self.state

    def ctrl(self):
        values=list(STATE.unpack(self.state)[25:33])
        if self.fault=='reported_ctrl':
            values[7]=-values[7]
        return values

    def queue_depth(self):
        return len(self.queue)+int(self.fault=='busy_queue' and not self.latched)

    def owner_ok(self):
        return self.fault!='no_owner'

    def environment(self):
        out=self.config['float_env'].copy()
        if self.fault=='bad_fp' or (self.fault=='late_fp' and self.returns):
            out['rounding']='toward_zero'
        if self.fault=='wrong_library':
            out['mujoco_hash']='e'*64
        return out

    def fcl(self):
        # Repeating archived distances is a software fixture, never represented as a fresh FCL query.
        rows=[dict(p,collision=False) for p in self.config['pairs']]
        state_hash=sha(self.state)
        if self.fault=='missing_pair':
            rows=rows[:-1]
        if self.fault=='wrong_pair':
            rows[-1]=rows[0]
        if self.fault=='collides' or (self.fault=='post_collides' and self.returns):
            rows[0]['collision']=True
        if self.fault=='post_local' and self.returns:
            rows[0]['distance_m']=0.0001
        if self.fault=='nonfinite':
            rows[0]['distance_m']=-1.
        if self.fault=='wrong_fcl_binding':
            state_hash='f'*64
        if self.fault=='fcl_changes_state':
            self.state=self.state[:-1]+b'\x7f'
        return dict(state_sha256=state_hash,pairs=rows,provenance='SOFTWARE_SUBSTITUTE')

    def integrate_once(self, consumption):
        require(consumption['mode']=='SOFTWARE_SUBSTITUTE' and consumption['spent'] is True and
                consumption['ticket']['claims']['domain']==TEST_DOMAIN, 'SUBSTITUTE_DOMAIN')
        require(sha(self.state)==consumption['pre_state_sha256'],'SUBSTITUTE_INPUT_CHANGED')
        require(not self.latched and self.entries==0, 'SECOND_STEP_FORBIDDEN')
        self.entries+=1
        require(self.fault!='during_call','SUBSTITUTE_CALL_INTERRUPTED')
        x=list(STATE.unpack(self.state))
        x[0]=0.002
        x[1:9]=self.config['q1']
        x[9:17]=self.config['v1']
        x[17:25]=self.config['warm1']
        if self.fault=='wrong_time':
            x[0]=.004
        if self.fault=='bad_warm':
            x[17]=2e4
        if self.fault=='changed_ctrl':
            x[31]=-.024
        if self.fault=='exogenous_change':
            x[33]+=1.
        self.state=STATE.pack(*x)
        self.returns+=1
        self.stop()

    def call_counts(self):
        return (self.entries,self.returns)

    def stop(self):
        self.stop_requests+=1
        self.latched=True
        self.queue.clear()

    def stop_latched(self):
        return self.latched

    def enqueue(self, command):
        require(not self.latched,'OLD_REFERENCE_REJECTED')
        self.queue.append(command)
