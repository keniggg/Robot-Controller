"""No dynamics. Extract compiled body frames from the authenticated 3.2.3 model in the isolated namespace."""
from pathlib import Path
import sys
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/'audit'))
from io06e import *
source=src('C','interval_transition/static_map.py')
sys.path.insert(0,str(source.parent));import static_map as sm
assert sm.coef_calls==0
m=sm.m
def body(x):return getattr(m,x)[m.jnt_bodyid].tolist()
g=get(src('C','equilibrium/bound_candidate.json'))
put('nonlinear_invariance/compiled.json',dict(parent=[int(m.body_parentid[b])-1 for b in m.jnt_bodyid],jnt_body=m.jnt_bodyid.tolist(),
 pos=body('body_pos'),quat=body('body_quat'),ipos=body('body_ipos'),iquat=body('body_iquat'),mass=body('body_mass'),inertia=body('body_inertia'),axis=m.jnt_axis.tolist(),q0=m.qpos0.tolist(),gravity=m.opt.gravity.tolist(),gains=g['kp'],damps=g['kv'],effort=m.actuator_forcerange.tolist(),center=g['q8'],reference=g['reference_q8'],eq_solimp=m.eq_solimp.tolist(),eq_solref=m.eq_solref.tolist(),diag=g['diag_approx'],timestep=float(m.opt.timestep),solver=int(m.opt.solver),iterations=int(m.opt.iterations),ls_iterations=int(m.opt.ls_iterations),tolerance=m.opt.tolerance,meaninertia=m.stat.meaninertia,model_sha256=sm.sha(sm.xml),mujoco=sm.mj.__version__,native_forwards=0,integrations=0))
