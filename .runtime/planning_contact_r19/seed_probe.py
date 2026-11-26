"""Inspect geometry-derived alternative separating-plane seed projections."""
import inspect
import json
import numpy as np
import scipy.optimize
from probe_domain import load, helper, OUTPUT, write, sha

args, reference, receipt = load(0)
original = scipy.optimize.minimize
captured = {}
def capture(*pos, **kw):
    captured['evaluate'] = inspect.getclosurevars(kw['constraints'][0]['fun']).nonlocals['evaluate']
    result = original(*pos, **kw)
    captured['optimized'] = np.asarray(result.x[:3])/1000.
    return result
scipy.optimize.minimize = capture
try:
    proposal, audit = helper.contact_joint_placement(**args)
finally:
    scipy.optimize.minimize = original
env = inspect.getclosurevars(captured['evaluate']).nonlocals
d = captured['optimized']
affine = env['affine']
values = [b+a@d for b,a in affine]
active = [int(np.argmax(v)) for v in values]
blocked = [i for i,v in enumerate(values) if v.max() <= 1e-9]
rows = []
for first in blocked:
    b,a = affine[first]
    for second in blocked:
        if first == second:
            continue
        cb,ca = affine[second]
        axis = ca[active[second]]
        deficit = -values[second][active[second]]
        cross = a@axis
        denom = 1.-cross**2
        wanted = -values[first]
        good = denom>1e-12
        weights = np.empty((len(a),2))
        weights[:,0] = np.divide(wanted-cross*deficit,denom,out=np.full(len(a),np.nan),where=good)
        weights[:,1] = np.divide(deficit-cross*wanted,denom,out=np.full(len(a),np.nan),where=good)
        steps = weights[:,0,None]*a+weights[:,1,None]*axis
        points = d+steps
        good &= (weights.min(axis=1)>=0.) & (np.linalg.norm(points,axis=1)<=args['maximum_translation_m'])
        # Proposal screening only; exact original contact kernel follows.
        good &= (np.min(env['supports'])+points@env['scene_normal']>=0.)
        ordered=np.flatnonzero(good)
        ordered=ordered[np.argsort(np.linalg.norm(steps[ordered],axis=1))]
        for index in ordered[:20]:
            rows.append(dict(changed_body=first,retained_body=second,axis_index=int(index),
                axis=a[index],distance_mm=float(np.linalg.norm(steps[index])*1000.),
                delta_mm=points[index]*1000.))
write('seed_projections.json',dict(rows=rows,execution_authorized=False,script_sha256=sha(__file__)))
for row in rows:print(json.dumps(row,default=lambda v:v.tolist()))
