"""Signature, binding, freshness and ledger-link checks; does not issue budgets."""
import hashlib
import json
import re
import time
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PublicKey
from cryptography.hazmat.primitives import serialization

TEST="TEST_SIGNING/PREBUILD04/WITNESS/v1"
PROD="OFF_GUEST_WITNESS/PREBUILD04/v1"
ZERO="0"*64
IDS=("request_id","trial_id","nonce","build_id")
HASHES=("xml_sha256","recipe_sha256","sdk_sha256","toolchain_sha256")
BIND=set(IDS+HASHES+("process_identity","snapshot_id"))
SIGNED_COMMON={"domain","kind","service_id","ledger_id","external_boot_epoch","key_fingerprint","issued_utc_ns","expires_utc_ns"}
def must(condition,code):
    if not condition:raise RuntimeError(code)
def enc(x):
    return json.dumps(x,sort_keys=True,separators=(",",":"),ensure_ascii=True,allow_nan=False).encode()
def digest(x):return hashlib.sha256(enc(x)).hexdigest()
def pub(key):
    return key.public_key().public_bytes(serialization.Encoding.Raw,serialization.PublicFormat.Raw)
def check_binding(b):
    must(isinstance(b,dict) and set(b)==BIND,"BINDING_FIELDS")
    must(all(isinstance(b[k],str) and 0<len(b[k])<=256 for k in IDS+("snapshot_id",)),"BINDING_ID")
    must(all(isinstance(b[k],str) and re.fullmatch("[0-9a-f]{64}",b[k]) for k in HASHES),"BINDING_HASH")
    p=b["process_identity"]
    must(isinstance(p,dict) and bool(p) and len(enc(p))<=16384,"PROCESS_BINDING")
def sign(key,pin,kind,boot,fields):
    now=time.time_ns()
    obj=dict(fields,domain=pin["domain"],kind=kind,service_id=pin["service_id"],
             ledger_id=pin["ledger_id"],external_boot_epoch=boot,key_fingerprint=pin["key_fingerprint"],
             issued_utc_ns=now,expires_utc_ns=now+pin["max_age_ns"])
    if kind=="RESERVATION":obj["current_event_hash"]=digest(obj)
    obj["signature"]=key.sign(enc(obj)).hex()
    return obj
def verify(msg,pin,kind,now=None):
    try:
        for k in ("domain","service_id","ledger_id","key_fingerprint"):
            must(msg[k]==pin[k],"WITNESS_IDENTITY_"+k.upper())
        must(msg["kind"]==kind,"MESSAGE_KIND")
        pk=bytes.fromhex(pin["public_key_hex"])
        must(hashlib.sha256(pk).hexdigest()==pin["key_fingerprint"],"TRUST_PIN_CHANGED")
        unsigned={k:v for k,v in msg.items() if k!="signature"}
        Ed25519PublicKey.from_public_bytes(pk).verify(bytes.fromhex(msg["signature"]),enc(unsigned))
        must(isinstance(msg["external_boot_epoch"],int) and msg["external_boot_epoch"]>=1,"BOOT_EPOCH")
        clock=time.time_ns() if now is None else now
        if now is not False:
            must(type(msg["issued_utc_ns"])==int and type(msg["expires_utc_ns"])==int and
                 msg["issued_utc_ns"]<=clock<msg["expires_utc_ns"] and
                 msg["expires_utc_ns"]-msg["issued_utc_ns"]<=pin["max_age_ns"],"RESPONSE_EXPIRED")
        if kind=="RESERVATION":
            must(msg["current_event_hash"]==digest({k:v for k,v in unsigned.items() if k!="current_event_hash"}),"EVENT_HASH")
            must(msg["consumed_build_budget"]==1 and msg["consumed_step_budget"]==0,"BUDGET")
        return msg
    except RuntimeError:raise
    except Exception as exc:raise RuntimeError("INVALID_WITNESS_SIGNATURE_OR_DATA") from exc
def verify_chain(events,seq,head,pin):
    for event in events:
        verify(event,pin,"RESERVATION",now=False)
        must(event["sequence"]==seq+1 and event["previous_event_hash"]==head,"CHAIN_DISCONTINUITY")
        seq,head=event["sequence"],event["current_event_hash"]
    return seq,head
