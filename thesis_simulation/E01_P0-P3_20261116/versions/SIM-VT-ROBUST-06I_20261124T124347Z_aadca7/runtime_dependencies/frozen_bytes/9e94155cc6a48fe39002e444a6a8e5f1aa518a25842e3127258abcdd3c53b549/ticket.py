"""Detached Ed25519 verification. Contains no signer or active execution authority."""
import hashlib
import json
import re
from cryptography.exceptions import InvalidSignature
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PublicKey

TEST_DOMAIN = 'SIM-VT-ROBUST-06G/TEST_ONLY/v1'
NATIVE_DOMAIN = 'SIM-VT-ROBUST-06G/NATIVE/v1'
FIELDS = {'domain','trial_id','nonce','identities','bundle_hash','step_count','step_size',
          'reference_index','issued_at_ns','expires_at_ns'}
ID_FIELDS = {'model_hash','scene_hash','initial_state_hash','equilibrium_hash','local_domain_hash',
             'terminal_set_hash','bench_path_hash','controller_hash','stop_owner_hash','watchdog_hash'}


class Blocked(RuntimeError):
    pass


def require(ok, reason):
    if not ok:
        raise Blocked(reason)


def canonical(obj):
    return json.dumps(obj, sort_keys=True, separators=(',', ':'), ensure_ascii=True,
                      allow_nan=False).encode('ascii')


def sha(data):
    return hashlib.sha256(data).hexdigest()


def verify(ticket, public_key, domain, trial_id, identities, bundle_hash, now_ns):
    require(ticket is not None, 'MISSING_TICKET')
    require(isinstance(ticket,dict) and set(ticket) == {'claims','signature_hex'}, 'TICKET_SCHEMA')
    claim = ticket['claims']
    require(isinstance(claim,dict) and set(claim) == FIELDS, 'TICKET_SCHEMA')
    require(isinstance(public_key,bytes) and len(public_key)==32, 'NO_TRUST_ANCHOR')
    try:
        Ed25519PublicKey.from_public_bytes(public_key).verify(bytes.fromhex(ticket['signature_hex']),
                                                              canonical(claim))
    except (TypeError,ValueError,InvalidSignature):
        raise Blocked('TICKET_SIGNATURE')
    require(claim['domain']==domain, 'TICKET_DOMAIN')
    require(isinstance(trial_id,str) and re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,95}',trial_id)
            and claim['trial_id']==trial_id,'TRIAL_ID_MISMATCH')
    require(isinstance(claim['nonce'],str) and re.fullmatch('[0-9a-f]{32}',claim['nonce']), 'TICKET_NONCE')
    require(set(identities)==ID_FIELDS and all(re.fullmatch('[0-9a-f]{64}',v) for v in identities.values()),
            'IDENTITY_SCHEMA')
    require(claim['identities']==identities,'TICKET_IDENTITY_MISMATCH')
    require(re.fullmatch('[0-9a-f]{64}',bundle_hash) and claim['bundle_hash']==bundle_hash,'BUNDLE_HASH')
    require(type(claim['step_count']) is int and claim['step_count']==1,'INVALID_STEP_COUNT')
    require(type(claim['step_size']) is float and claim['step_size']==0.002,'INVALID_STEP_SIZE')
    require(type(claim['reference_index']) is int and claim['reference_index']==0,'INVALID_REFERENCE_INDEX')
    require(type(claim['issued_at_ns']) is int and type(claim['expires_at_ns']) is int and
            0 < claim['issued_at_ns'] <= now_ns < claim['expires_at_ns'],'TICKET_TIME_WINDOW')
    return claim
