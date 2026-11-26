"""Read-only binding of native software-owner feedback and certified static-domain geometry."""
import math
class DomainEvidence:
    def __init__(self,binding,domain,pair_rows,receipt,checked_digest):
        pair_set={(r['geometry_1'],r['geometry_2']) for r in pair_rows}
        assert receipt['physical_steps']==0 and checked_digest==binding['continuous_certificate_hash']
        if len(pair_rows)!=425 or len(pair_set)!=85 or any(int(r['collision']) for r in pair_rows):
            raise ValueError('incomplete native FCL snapshot set')
        if binding['unresolved']!=0 or binding['interval_pairs']!=85 or binding['continuous_lower_m']<=0:raise ValueError('continuous geometry certificate incomplete')
        self.ids={k:binding[k] for k in ('model_hash','scene_hash','local_domain_hash','equilibrium_hash','controller_hash','source_state_hash','path_hash','roster_hash','continuous_certificate_hash')}
        self.limits=tuple(zip(domain['lower'],domain['upper']))
    def covers(self,identities,state):
        return bool(len(state)==24 and all(identities.get(k)==h for k,h in self.ids.items()) and
                    all(math.isfinite(x) and a<=x<=b for x,(a,b) in zip(state[:8],self.limits)))
def receive(owner,since,event,identity,row,ref,clock,state):
    """Read the owner's verified feed-forward echo and emitted feedback records under its own lock."""
    with owner._lock:
        new=owner._events[since:]
        feedback=[ev for ev in new if ev['event']=='feedback']
        if len(feedback)!=1 or not new or new[-1]['event_index']!=event['event_index']:return False
        item=feedback[0]
        for ev in (item,event):
            if (any(ev.get(k)!=v for k,v in identity.items()) or ev['source_step']!=clock.step or ev['sim_time_ns']!=clock.sim_ns
              or ev['wall_time_ns']!=clock.wall_ns or not ev['stop_latched'] or ev['reference_index']!=row
              or ev['arm_index']!=row or ev['finger_index']!=row or tuple(ev['q_reference8'])!=tuple(ref)):return False
        return bool(item['feedback_valid'] and tuple(item['q_actual8'])==tuple(state[:8]) and
              tuple(item['dq_actual8'])==tuple(state[8:16]) and tuple(item['reference_echo8'])==tuple(ref))
