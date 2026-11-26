from pathlib import Path
from hashlib import sha256
import json
d=Path(__file__).resolve().parent.parent
parent=d.parent/'SIM-VT-ROBUST-06K-PREBUILD-02_20261125T045822Z_a27c29'
k=d.parent/'SIM-VT-ROBUST-06K_20261125T033326Z_ba3d6e'
rows=[]
def add(p,expected,authority):
 h=sha256(p.read_bytes()).hexdigest()
 assert expected is None or h==expected,p
 rows.append(dict(path=str(p),sha256=h,size=p.stat().st_size,reference=authority))
manifest={x[66:]:x[:64] for x in (parent/'SHA256SUMS').read_text().splitlines()}
for f in ['edge_machine.py','frozen_events.py','sdk_decoder_fixture.json','static_audit.json','strict_worker/strict_prospective_worker.o','strict_worker/build_only_worker.c','strict_worker/readback.json','live_probe/register_fixture.c','live_probe/observe_probe.py','live_probe/run_probe.py','live_probe/attempt02/receipt.json']:
 name='counter_link/'+f;add(parent/name,manifest[name],str(parent/'SHA256SUMS'))
a=json.loads((parent/'counter_link/static_audit.json').read_text())
for name in ['observe.py','frozen_profile.json']:
 p=k/'compiler_step_accounting'/name;add(p,a['sources'][str(p)],'PREBUILD02/static_audit.json')
for name in ['probe_identity.json','frozen_probe.c']:
 p=k/'compiler_step_accounting'/name;add(p,None,'current source rehash; not itself a signed artifact')
pin=json.loads((k/'compiler_step_accounting/probe_identity.json').read_text())['frozen_probe']
add(k/'compiler_step_accounting/frozen_probe',pin,'06K/probe_identity.json')
sdk=next(p for p in a['sources'] if p.endswith('libmujoco.so.3.2.3'));add(Path(sdk),a['sources'][sdk],'PREBUILD02/static_audit.json')
(d/'counter_integration/consumed_inputs.json').write_text(json.dumps(rows,indent=2,ensure_ascii=False)+'\n')
for name in ['edge_machine.py','frozen_events.py']:
 (d/'counter_integration'/name).write_bytes((parent/'counter_link'/name).read_bytes())
