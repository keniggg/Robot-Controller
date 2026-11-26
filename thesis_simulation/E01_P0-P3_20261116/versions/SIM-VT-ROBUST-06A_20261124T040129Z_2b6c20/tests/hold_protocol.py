"""Inert interval counter for post-STOP observability and terminal failure semantics."""
import json
from test_local_integration import R,Trial,ReferenceSchedule,digest
path=R/'bench_trajectory/bench_path.npz'
sc=ReferenceSchedule.from_frozen_path(path,digest(path))
domain=json.loads((R/'local_safe_domain/local_safe_domain.json').read_bytes())
c=Trial('persistent_freeze_observation',sc,domain)
c.read(0)
c.stop()
for k in range(9):
    if k:c.read(k)
    result=c.port.one_interval(c.clock())
    assert result['status']=='INTERVAL_CONSUMED'
    assert c.m.echo()==sc.at(0) and c.m.count==0
assert c.o.events[-1]['state']=='HOLDING' and c.m.intervals==9
c.read(9,vel=[.04]+[0.]*7)
assert c.port.one_interval(c.clock())['status']=='BLOCKED' and c.m.intervals==9
r=dict(status='PASS',counter_intervals_while_latched=9,shadow_reference_updates_after_freeze=c.m.count,
    witnessed_states=[x['state'] for x in c.o.events if x['event'] in ('reference_freeze','arm_settled','finger_settled','all_settled','hold_start','fault')],
    interval_attempt_after_fault='BLOCKED',physics_steps=0,formal_trials=0,scope='software identity-bound interval counter, no MuJoCo')
with (R/'tests/hold_protocol.json').open('x') as f:json.dump(r,f,indent=2)
print(r)
