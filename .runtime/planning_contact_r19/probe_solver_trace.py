"""Diagnose numerical iterations only; original production limits unchanged."""
import inspect
import json
import numpy as np
import scipy.optimize
from probe_domain import load, helper, OUTPUT, write, sha

args, reference, receipt = load(0)
original = scipy.optimize.minimize
rows=[]
def capture(*pos,**kw):
    evaluate=inspect.getclosurevars(kw['constraints'][0]['fun']).nonlocals['evaluate']
    env=inspect.getclosurevars(evaluate).nonlocals
    def callback(x):
        row=dict(delta_mm=x[:3].tolist(),epigraph_mm=float(x[3]),margins_mm=(evaluate(x[:3])*1000.).tolist(),evaluations=len(env['cache']))
        rows.append(row)
    kw['callback']=callback
    return original(*pos,**kw)
scipy.optimize.minimize=capture
try:
    proposed,audit=helper.contact_joint_placement(**args)
finally:
    scipy.optimize.minimize=original
write('solver_trace_v2a.json',dict(audit=audit,iterations=rows,execution_authorized=False,helper_sha256=sha(helper.__file__)))
print(json.dumps(dict(audit=audit,iterations=rows)))
