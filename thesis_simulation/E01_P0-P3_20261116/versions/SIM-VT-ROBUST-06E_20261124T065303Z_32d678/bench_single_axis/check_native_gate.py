"""Invoke only the original pure permission check with its actual sealed negative receipt."""
from pathlib import Path
import sys,time
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'controller_integration'))
from source06e import *
def main(archive):
    for n in ['controller_integration/native_port.py','controller_integration/frozen.py','admission/first_integration.json']:
        source(A,n)
    permit=read(A/'admission/first_integration.json')
    if permit['first_integration']!='BLOCKED':raise RuntimeError('Gate no longer fixed-negative; stop read-only probe')
    sys.path.insert(0,str(A/'controller_integration'))
    from native_port import GuardFailure,verify_native_permission
    bind=read(source(C,'geometry_binding/binding.json'))
    ids={k:bind[k] for k in ('model_hash','scene_hash','source_state_hash','path_hash')}
    snap=digest(source(A,'admission/first_integration.json'))
    try:verify_native_permission(ids,snap,time.monotonic_ns())
    except GuardFailure as e:reason=str(e)
    else:raise RuntimeError('frozen native guard returned unexpected pass')
    assert reason=='integration_blocked'
    try:verify_native_permission(ids,'0'*64,time.monotonic_ns())
    except GuardFailure as e:wrong=str(e)
    else:raise RuntimeError('unbound native guard unexpectedly passed')
    assert wrong=='no_bound_admission'
    out=dict(actual_original_module=str(A/'controller_integration/native_port.py'),actual_function='verify_native_permission',
       original_gate_sha256=digest(A/'controller_integration/native_port.py'),original_receipt_sha256=snap,
       original_receipt_result=permit['first_integration'],original_refusal=reason,changed_receipt_refusal=wrong,
       calls=2,native_sink_constructed=False,writer_constructed=False,private_MjData_created=False,control_updates=0,native_steps=0,
       scope='The legacy native port resolves HERE to 06A and checks its own path hash and receipt. This offline 06E recovery does not activate that writer. Any future new research launcher requires a distinct reviewed admission and a compiler/physics identity bound to the actual staged 06C path.')
    if archive:stamp('bench_single_axis/native_gate_receipt.json',out)
    print(reason,wrong)
if __name__=='__main__':main('--archive' in sys.argv)
