"""0 -> 8 command progression -> frozen hold on the real frozen schedule and isolated mirror."""
import json
from test_local_integration import R,Trial,ReferenceSchedule,digest
p=R/'bench_trajectory/bench_path.npz'
s=ReferenceSchedule.from_frozen_path(p,digest(p))
c=Trial('start_and_native_port_auth',s,json.loads((R/'local_safe_domain/local_safe_domain.json').read_bytes()))
assert c.port._last_written==0 and c.m.echo()==s.at(0)
attempts=[]
for action in (lambda:c.m.emit(s.at(0),0),lambda:c.m._physics_step_at_authorized_boundary(0)):
    try:action()
    except ValueError as e:attempts.append(str(e))
assert attempts==['missing_control_owner_capability']*2 and c.m.count==c.m.intervals==0
for k in range(16):
    assert c.read(k)['status']!='BLOCKED'
    if 0<k<=8:
        t=c.port.prepare(c.clock())
        assert c.port.commit(t,c.clock(),c.ids)['status']=='COMMITTED_SOFTWARE'
    if k==8:assert c.stop()['status']=='STOP'
    assert c.port.one_interval(c.clock())['status']=='INTERVAL_CONSUMED'
    assert c.m.echo()==s.at(min(k,8))
assert c.m.count==8 and c.m.intervals==16 and c.o.events[-1]['state']=='HOLDING'
r=dict(status='PASS',software_grid=list(range(16)),initial_reference_already_equal=True,step0_synthetic_writes=0,
       last_selected_index=8,accepted_shadow_writes=c.m.count,accepted_shadow_intervals=c.m.intervals,
       terminal_owner_state=c.o.events[-1]['state'],direct_write_and_step_withheld=attempts,
       native_MjData_writes=0,physics_steps=0)
with (R/'tests/step0_capability.json').open('x') as f:json.dump(r,f,indent=2)
print(r)
