"""Inspect separating-axis branches of a saved endpoint placement problem."""
import inspect
import json
import sys
import time
import numpy as np
import scipy.optimize
from probe_domain import load, helper, OUTPUT, write, sha

args, reference, receipt = load(0)
saved = scipy.optimize.minimize
captured = {}
def capture(*pos, **kw):
    captured['evaluate'] = inspect.getclosurevars(kw['constraints'][0]['fun']).nonlocals['evaluate']
    result = saved(*pos, **kw)
    captured['optimized'] = np.asarray(result.x[:3])/1000.
    return result
scipy.optimize.minimize = capture
try:
    proposal, audit = helper.contact_joint_placement(**args)
finally:
    scipy.optimize.minimize = saved
env = inspect.getclosurevars(captured['evaluate']).nonlocals
delta = captured['optimized']
best = np.asarray(json.loads((OUTPUT/'domain_00.json').read_bytes())['all_starts'][0]['delta_mm'])/1000.
rows = []
for index, (b, a) in enumerate(env['affine']):
    old_values, best_values = b+a@delta, b+a@best
    old_order = np.argsort(old_values)[::-1]
    best_order = np.argsort(best_values)[::-1]
    top = sorted(set(old_order[:10].tolist()+best_order[:10].tolist()))
    rows.append(dict(body_index=index, axis_count=len(b),
        old_winner=int(old_order[0]), best_winner=int(best_order[0]),
        axes=[dict(index=i, margin_old_mm=float(old_values[i]*1000.),
                   margin_best_mm=float(best_values[i]*1000.), normal_base=a[i].tolist()) for i in top]))
result = dict(original=audit, delta=delta, best=best, rows=rows, input_receipt=reference,
              execution_authorized=False, script_sha256=sha(__file__))
write('branch_inspection.json',result)
for row in rows:
    print(json.dumps(row), flush=True)
