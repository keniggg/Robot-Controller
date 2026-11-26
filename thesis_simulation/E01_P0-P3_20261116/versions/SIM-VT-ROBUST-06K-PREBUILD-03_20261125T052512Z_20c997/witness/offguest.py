"""Offline validation of a signed off-guest protocol response. No networking or grant."""
import hashlib
import time
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PublicKey
from observer.protocol import canonical

DOMAIN="PREBUILD03/OFF_GUEST/HEAD/v1"
FIELDS={"domain","service_id","ledger_id","challenge","trial_id","sequence","tip",
        "sealed","issued_utc_ns","expires_utc_ns","boot_epoch"}

def verify_head(config, reply, expected, now_ns=None):
    # All trust and minimum sequence must come from outside the guest snapshot.
    if not config or not config.get("independently_provisioned_public_key_hex"):
        return {"status":"OFF_GUEST_WITNESS_UNBOUND","allow":False}
    try:
        key=bytes.fromhex(config["independently_provisioned_public_key_hex"])
        if hashlib.sha256(key).hexdigest()!=config["independent_key_sha256"]:
            raise ValueError("FINGERPRINT")
        body=reply["body"]; sig=bytes.fromhex(reply["signature"])
        if set(body)!=FIELDS or body["domain"]!=DOMAIN or body["service_id"]!=config["service_id"]:
            raise ValueError("DOMAIN_OR_SERVICE")
        if set(expected)!={"ledger_id","challenge","trial_id","sequence","tip","boot_epoch","sealed"}:
            raise ValueError("EXPECTED_FIELDS")
        if any(body[k]!=v for k,v in expected.items()) or type(body["sequence"])!=int or body["sequence"]<1:
            raise ValueError("BINDINGS")
        if not isinstance(body["sealed"],bool) or not isinstance(body["challenge"],str) or len(body["challenge"])<32:
            raise ValueError("CHALLENGE")
        if len(bytes.fromhex(body["tip"]))!=32 or not body["boot_epoch"]: raise ValueError("HEAD")
        clock=time.time_ns() if now_ns is None else now_ns
        if not body["issued_utc_ns"]<=clock<body["expires_utc_ns"] or body["expires_utc_ns"]-body["issued_utc_ns"]>config["max_age_ns"]:
            raise ValueError("STALE")
        Ed25519PublicKey.from_public_bytes(key).verify(sig,canonical(body))
        return {"status":"SIGNED_RESPONSE_VERIFIED","allow":False,
                "online_service_deployment_verified":False}
    except (KeyError,TypeError,ValueError,OverflowError):
        return {"status":"DENY_INVALID_WITNESS","allow":False}
    except Exception as e:
        return {"status":"DENY_SIGNATURE_OR_PROTOCOL","error":type(e).__name__,"allow":False}
