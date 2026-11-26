"""Signed, process-local software-test records. Has no model or hardware API."""
import hashlib
import json
import os
from pathlib import Path
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PublicKey

DOMAIN = "PREBUILD03/SOFTWARE_FIXTURE/OBSERVER/v1"
ORDER = ("REQUEST","BUDGET_RESERVED","PREPARED","PARENT_ACK","FINAL_CHECK","GRANT",
         "COUNTER_ARMED","STEP_ENTRY","STEP_RETURN","COMPLETED","EXIT")
FINAL = {"EXIT","FAULT","CRASH","TIMEOUT"}
ZERO = "0" * 64

def canonical(obj):
    return json.dumps(obj, ensure_ascii=True, allow_nan=False, sort_keys=True,
                      separators=(",",":")).encode("utf8")

def digest(obj):
    return hashlib.sha256(canonical(obj)).hexdigest()

def process_identity(pid=None):
    n = os.getpid() if pid is None else int(pid)
    stat = Path("/proc",str(n),"stat").read_text().rsplit(")",1)[1].split()
    return {"pid":n, "boot_id":Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
            "start_ticks":int(stat[19])}

def verify_event(event, public_hex, seq, prev):
    if event["public_key_hex"] != public_hex or event["domain"] != DOMAIN:
        raise ValueError("OBSERVER_KEY_OR_DOMAIN_MISMATCH")
    if event["sequence"] != seq or event["previous_event_hash"] != prev:
        raise ValueError("OBSERVER_SEQUENCE_MISMATCH")
    unsigned = {k:v for k,v in event.items() if k not in ("current_event_hash","observer_signature")}
    if digest(unsigned) != event["current_event_hash"]:
        raise ValueError("OBSERVER_EVENT_HASH_MISMATCH")
    Ed25519PublicKey.from_public_bytes(bytes.fromhex(public_hex)).verify(
        bytes.fromhex(event["observer_signature"]), DOMAIN.encode()+b"\0"+bytes.fromhex(event["current_event_hash"]))
