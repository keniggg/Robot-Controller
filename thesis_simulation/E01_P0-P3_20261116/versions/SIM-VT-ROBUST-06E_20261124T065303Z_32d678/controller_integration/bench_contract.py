"""06E zero-motion fixture. No integration API, controller writer, ROS or device transport.

The preflight always reads the staged files itself. A valid identity check is a
read-only preparation result. There is no API to submit a movement or reset STOP.
"""
from pathlib import Path
import sys,hashlib,json
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'controller_integration'))
from source06e import *
def compare_identity(expected,observed):
    missing=sorted(set(expected)-set(observed));unknown=sorted(set(observed)-set(expected))
    changed=sorted(k for k in expected.keys()&observed.keys() if expected[k]!=observed[k])
    return dict(consistent=not(missing or unknown or changed),missing=missing,unknown=unknown,changed=changed)
def independent_identities():
    b=read(source(C,'geometry_binding/binding.json'))
    ctrl={k:digest(source(P,'source/'+k)) for k in ['stop_owner.py','stop_owner_adapter.py']}
    ctrl.update({k:digest(source(A,'controller_integration/'+k)) for k in ('boundary.py','native_port.py')})
    raw_state=np.load(ROOT/'bench_single_axis/new_initial_108.npy',allow_pickle=False)
    if raw_state.shape!=(108,):raise ValueError('invalid integration state array')
    return dict(model_hash=digest(source(P,'models/stop_bench/model.xml')),scene_hash=digest(source(P,'models/stop_bench/scene_contract.json')),
        initial_state_hash=hashlib.sha256(raw_state.tobytes()).hexdigest(),equilibrium_hash=digest(source(C,'equilibrium/bound_candidate.json')),
        local_domain_hash=digest(source(C,'geometry_binding/local_safe_domain.json')),
        bench_path_hash=digest(ROOT/'bench_single_axis/bench_path.npz'),
        controller_hash=hashlib.sha256(json.dumps(ctrl,sort_keys=True,separators=(',',':')).encode()).hexdigest(),
        stop_owner_hash=ctrl['stop_owner.py'],watchdog_hash=digest(ROOT/'wallclock_watchdog/fail_closed.py'))
def actual_identity():
    values=independent_identities()
    values['terminal_set_hash']=digest(ROOT/'terminal_candidates/selected_shape_definition.json')
    return values
def check():
    if not __debug__:raise RuntimeError('use ordinary Python for artifact verification')
    from frozen_bench import EXPECTED, SUPPORTING
    try:
        identity=compare_identity(EXPECTED,actual_identity())
        mismatch=[n for n,h in SUPPORTING.items() if digest(ROOT/n)!=h]
    except (OSError,ValueError,KeyError,TypeError) as exc:
        return dict(status='BLOCKED',reason='source_readback_failed',detail=str(exc),physical_motion_permitted=False,permitted_native_steps=0)
    return dict(status='BOUND_ZERO_MOTION' if identity['consistent'] and not mismatch else 'BLOCKED',
         identity=identity,altered_support=mismatch,physical_motion_permitted=False,permitted_native_steps=0)
class ClosedTrial:
    """Pure, irreversible reference fence exposing a readback; caller has no execution channel."""
    def __init__(self):self.latched=True
    def request_resume(self,hold_complete,new_authorization=None):
        return 'BLOCKED_NEW_INDEPENDENT_TRIAL_REQUIRED'
if __name__=='__main__':print(check())
