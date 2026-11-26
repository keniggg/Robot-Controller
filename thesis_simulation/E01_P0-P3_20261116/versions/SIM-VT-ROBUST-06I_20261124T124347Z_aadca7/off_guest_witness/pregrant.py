"""Read-only evidence sample. The result neither authorizes motion nor fences post-grant VM snapshots."""
import re

def inspect_reservation(*,read_remote,expected,source_monotonic_ns,deadline_ns):
    required={'ledger_id','instance_id','epoch','reservation_seq','reservation_sha256','status'}
    if type(expected)!=dict or set(expected)!=required or expected['status']!='PERMANENTLY_RESERVED':
        raise ValueError('INCOMPLETE_ORIGIN')
    if any(type(expected[k]) is not int or expected[k]<=0 for k in ('epoch','reservation_seq')):
        raise ValueError('INCOMPLETE_ORIGIN')
    if not all(isinstance(expected[k],str) and expected[k] for k in ('instance_id','ledger_id')) or not re.fullmatch('[0-9a-f]{64}',expected['reservation_sha256']):
        raise ValueError('INCOMPLETE_ORIGIN')
    began=source_monotonic_ns()
    if not 0<began<deadline_ns:raise ValueError('PREGRANT_DEADLINE')
    try:
        observed=read_remote()
    except (ConnectionError,TimeoutError,OSError) as exc:
        raise ValueError('WITNESS_UNAVAILABLE_PERMANENTLY_CLOSE') from exc
    if type(observed)!=dict or set(observed)!=required or any(type(observed[k]) is not type(v) or observed[k]!=v for k,v in expected.items()):
        raise ValueError('WITNESS_RESERVATION_MISMATCH')
    if not began<=source_monotonic_ns()<deadline_ns:raise ValueError('PREGRANT_DEADLINE')
    return {'status':'CURRENT_RECEIPT_MATCHES','motion_authorized':False}
