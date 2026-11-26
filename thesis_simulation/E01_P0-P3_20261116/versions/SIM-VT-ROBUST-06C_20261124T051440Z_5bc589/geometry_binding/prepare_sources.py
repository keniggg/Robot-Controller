"""Bind the frozen domain proof implementation to the newly selected anchor."""
import hashlib, json
from pathlib import Path
here = Path(__file__).resolve().parent
parent = here.parents[1] / 'SIM-VT-ROBUST-06A_20261124T040129Z_2b6c20'
manifest = {line.split('  ',1)[1]:line.split('  ',1)[0] for line in (parent/'SHA256SUMS').read_text().splitlines()}
def original(name):
    p=parent/'local_safe_domain'/name
    assert hashlib.sha256(p.read_bytes()).hexdigest()==manifest['local_safe_domain/'+name]
    return p.read_text()
def put(name,txt):
    with (here/name).open('x') as f:f.write(txt)
common=original('common.py')
old="""center=np.array(scene[config['reference_field']])
width=np.array(config['actual_half_width'])
lo=center-width;hi=center+width"""
new="""center=np.array(json.loads((ROOT/'equilibrium/bound_candidate.json').read_bytes())['q8'])
lo=np.array(config['frozen_lower']); hi=np.array(config['frozen_upper'])
width=np.maximum(center-lo,hi-center)
assert np.all(lo<center) and np.all(center<hi)"""
assert common.count(old)==1
put('common.py',common.replace(old,new))
proof=original('prove_domain.py')
assert proof.count("half_width_design=width.tolist()")==1
proof=proof.replace('half_width_design=width.tolist()', 'max_radius_from_new_anchor=width.tolist(),lower_from_anchor=(center-lo).tolist(),upper_from_anchor=(hi-center).tolist()')
proof=proof.replace('fixed_nominal_fingers_m=center[6:].tolist()', "nominal_finger_reference_m=json.loads((ROOT/'equilibrium/bound_candidate.json').read_bytes())['reference_q8'][6:],actual_fingers_at_anchor_m=center[6:].tolist()")
put('prove_domain.py',proof)
domain=json.loads(original('local_safe_domain.json'))
put('domain_config.json',json.dumps(dict(frozen_lower=domain['lower'],frozen_upper=domain['upper'],source=parent.name,
   old_domain_hash=manifest['local_safe_domain/local_safe_domain.json'],parent_solver_sha256={n:manifest['local_safe_domain/'+n] for n in ['common.py','prove_domain.py']},
   anchor_file='equilibrium/bound_candidate.json',anchor_sha256=hashlib.sha256((here.parent/'equilibrium/bound_candidate.json').read_bytes()).hexdigest()),indent=2)+'\n')
