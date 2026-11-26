"""Offline public evidence examiner. No signer, executor, hardware or transport.
The detached record digest must come from independently authenticated custody.
"""
import hashlib
import json
import re
from pathlib import Path
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PublicKey

CANDIDATE='2f9edc7d660b270efa74136efb52cbd4b54c15313e6b90059f8013ab33b77a08'
H_TEST='d437ed6381ae11eecc553919ef8627899cd1ef49bd8e2b7c10f2d81fe3dc7dc6'
RELEASE_HASH='564b5b76f98c0f69cb62e6c6862a69ecc10c5e13869f3592d4d5aea2c2f2ff7a'
PREFIX='SIM-VT-ROBUST-06H/'
AUTH=PREFIX+'PRODUCTION_AUTHORIZATION/v1'
RESERVE=PREFIX+'PRODUCTION_WITNESS_RESERVATION/v1'
FINAL=PREFIX+'PRODUCTION_WITNESS/v1'
TEST='SIM-VT-ROBUST-06I/QUALIFICATION_ONLY/v1'
EDGE='SIM-VT-ROBUST-06H/FIRST_2MS'

def require(ok,code):
    if not ok: raise ValueError(code)

def sha(blob):
    return hashlib.sha256(blob).hexdigest()

def canonical(obj):
    return json.dumps(obj,sort_keys=True,separators=(',',':'),ensure_ascii=True,allow_nan=False).encode('ascii')

def unique_object(pairs):
    result={}
    for k,v in pairs:
        require(k not in result,'DUPLICATE_FIELD')
        result[k]=v
    return result

def load_record(raw):
    return json.loads(raw,object_pairs_hook=unique_object)

def is_hash(h):
    return isinstance(h,str) and bool(re.fullmatch('[a-f0-9]{64}',h))

def text(s):
    return isinstance(s,str) and bool(s.strip())

def verify_enrollment(raw,externally_confirmed_digest,issuer_key,witness_key,excluded=()):
    require(is_hash(externally_confirmed_digest) and sha(raw)==externally_confirmed_digest,'NO_EXTERNAL_RECORD_PIN')
    record=load_record(raw)
    require(record['format']=='SIM-VT-ROBUST-06I/ENROLLMENT/v1' and text(record['independent_confirmation_record_id']),'NO_APPROVAL_RECORD')
    for role,purpose,key in [('authority','PRODUCTION_AUTHORIZATION',issuer_key),('witness','PRODUCTION_WITNESS',witness_key)]:
        r=record[role]
        require(r['role']=='production-'+role and r['purpose']==purpose,'WRONG_ROLE')
        require(text(r['owner_id']) and text(r['organization']) and is_hash(r['custody_evidence_sha256']),'CUSTODIAN')
        require(type(key) is bytes and len(key)==32 and sha(key)==r['key_sha256'],'KEY_BYTES_OR_PIN')
        require(sha(key) not in {CANDIDATE,H_TEST,*excluded},'KNOWN_NONPRODUCTION_KEY')
    require(issuer_key!=witness_key and record['authority']['owner_id']!=record['witness']['owner_id'],'SHARED_ROLE')
    scope=record['scope']
    require(canonical(scope)==canonical(dict(release_manifest_sha256=RELEASE_HASH,edge_id=EDGE,
        step_count=1,step_size_s=.002,reference_index=0)),'RELEASE_SCOPE')
    off=record['off_guest']
    require(all(text(off[k]) for k in ['service_id','ledger_id']) and
            all(is_hash(off[k]) for k in ['ledger_origin_sha256','service_identity_sha256','fencing_evidence_sha256']) and
            off['guest_and_witness_rollback_domains_separate'] is True,'CUSTODY_EVIDENCE_INCOMPLETE')
    return {'evidence_digest_checked':True,'external_deployment_observed':False,'motion_authorized':False}

def verify_reservation(envelope,public_key,independent_pin,expected,*,test_only=False):
    """Validate the frozen 13-field reservation ABI; never create a reservation signature."""
    domain=TEST if test_only else RESERVE
    require(type(public_key) is bytes and len(public_key)==32 and sha(public_key)==independent_pin,'UNTRUSTED_WITNESS_KEY')
    require(test_only or independent_pin not in {CANDIDATE,H_TEST},'KNOWN_NONPRODUCTION_KEY')
    require(set(envelope)=={'claim','signature_hex'},'ENVELOPE')
    claim=envelope['claim']
    required={'domain','trial_id','nonce','ticket_sha256','freeze_sha256','state_sha256','release_manifest_sha256','edge_id',
              'boot_id','parent_pid','worker_pid','reservation_seq','status'}
    require(set(claim)==required and set(expected)==required-{'domain','reservation_seq','status'},'FIELDS')
    require(claim['domain']==domain and claim['status']=='PERMANENTLY_RESERVED','DOMAIN_OR_STATE')
    require(all(type(claim[k]) is int and claim[k]>0 for k in ['parent_pid','worker_pid','reservation_seq']), 'RESERVATION_NUMBERS')
    require(all(claim[k]==v for k,v in expected.items()),'RESERVATION_BINDING')
    if not test_only:require(claim['edge_id']==EDGE and claim['release_manifest_sha256']==RELEASE_HASH,'NOT_FROZEN_EXECUTION_EDGE')
    Ed25519PublicKey.from_public_bytes(public_key).verify(bytes.fromhex(envelope['signature_hex']),canonical(claim))
    return {'verified_reservation_sequence':claim['reservation_seq'],'motion_authorized':False}
