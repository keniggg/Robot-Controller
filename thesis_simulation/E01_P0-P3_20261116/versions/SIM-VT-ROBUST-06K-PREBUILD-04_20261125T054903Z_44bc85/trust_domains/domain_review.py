"""Read-only review of independently pinned public registries. Contains no signer or execution path."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import re
from pathlib import Path

from legacy.review import receipt_review as legacy

POLICY = {
    "TEST_SIGNING": ("fixture_attestation", "software_tester"),
    "RELEASE_CANDIDATE": ("candidate_manifest", "release_reviewer"),
    "PRODUCTION_AUTHORIZATION": ("isolated_build_receipt", "independent_build_approver"),
    "OFF_GUEST_WITNESS": ("external_reservation", "independent_witness_operator"),
}
REQUEST = "06K-ba3d6e-build-01"
FORMAL = "PRODUCTION_AUTHORIZATION"
FIELDS = set("domain role signed_object key_id public_key_hex public_key_sha256 subject source_reference not_before expires_at status revocation_reference".split())
HEX = re.compile("[0-9a-f]{64}")
def require(ok, reason):
    if not ok:
        raise ValueError(reason)

def sha(raw):
    return hashlib.sha256(raw).hexdigest()

def timestamp(value):
    require(isinstance(value,str) and re.fullmatch(r"[0-9]{4}-[0-9]{2}-[0-9]{2}T[0-9]{2}:[0-9]{2}:[0-9]{2}(?:\.[0-9]{1,6})?Z",value),"UTC_FORMAT")
    return datetime.fromisoformat(value[:-1] + "+00:00")

def bounded(path):
    return legacy.read_doc(Path(path))

def registry_key(raw, trusted_digest, domain, now):
    require(trusted_digest is not None, "TRUST_SOURCE_UNBOUND")
    require(sha(raw) == trusted_digest, "REGISTRY_DIGEST")
    doc = legacy.strict_json(raw)
    require(set(doc) == {"schema","request_id","as_of","refresh_by","bindings"} and doc["schema"]=="PREBUILD04-PUBLIC-REGISTRY/v1" and doc["request_id"]==REQUEST,"REGISTRY_SCOPE")
    require(timestamp(doc["as_of"]) <= now < timestamp(doc["refresh_by"]), "REGISTRY_STALE_OR_FUTURE")
    require(type(doc["bindings"]) is list and len(doc["bindings"]) <= 4,"BINDINGS")
    keys, ids, domains = set(), set(), {}
    for b in doc["bindings"]:
        require(type(b) is dict and set(b)==FIELDS and all(isinstance(v,str) and v.strip() for v in b.values()),"KEY_FIELDS")
        name = b["domain"]
        require(name in POLICY and (b["signed_object"],b["role"])==POLICY[name],"DOMAIN_POLICY")
        require(b["status"] in {"ACTIVE","REVOKED"} and timestamp(b["not_before"])<timestamp(b["expires_at"]),"KEY_POLICY")
        require(HEX.fullmatch(b["public_key_hex"]) and sha(bytes.fromhex(b["public_key_hex"]))==b["public_key_sha256"],"KEY_DIGEST")
        require(name not in domains and b["public_key_sha256"] not in keys and b["key_id"] not in ids,"CROSS_DOMAIN_KEY_REUSE")
        if name in {FORMAL,"OFF_GUEST_WITNESS"}:
            require(b["public_key_sha256"] not in legacy.EXCLUDED_KEYS,"HISTORICAL_TEST_OR_RELEASE_KEY")
        keys.add(b["public_key_sha256"]); ids.add(b["key_id"]); domains[name] = b
    require(domain in domains,"TRUST_SOURCE_UNBOUND")
    key = domains[domain]
    require(key["status"]=="ACTIVE","KEY_REVOKED")
    require(timestamp(key["not_before"])<=now<timestamp(key["expires_at"]),"KEY_EXPIRED_OR_FUTURE")
    return key

def verify_probe(envelope, key, expected_domain, expected_transcript):
    """Only a software-domain attestation, bound to its caller's expected transcript digest."""
    claim = envelope["claim"]
    require(expected_domain=="TEST_SIGNING" and key["domain"]==expected_domain,"PROBE_DOMAIN")
    require(set(claim)=={"domain","request_id","key_id","object","transcript_sha256"} and claim["domain"]==expected_domain and claim["request_id"]==REQUEST and claim["object"]==POLICY[expected_domain][0] and key["key_id"]==claim["key_id"] and HEX.fullmatch(claim["transcript_sha256"]),"PROBE_CLAIM")
    require(claim["transcript_sha256"]==expected_transcript,"TRANSCRIPT_MISMATCH")
    legacy.verify_signature(bytes.fromhex(key["public_key_hex"]),b"PREBUILD04-TEST-ATTESTATION\x00"+legacy.canonical(claim),bytes.fromhex(envelope["signature_hex"]))

def review_approval(receipt, registry, pin, now):
    if receipt is None or not Path(receipt).exists():
        return "NOT_FOUND"
    require(registry is not None and pin is not None,"TRUST_SOURCE_UNBOUND")
    key = registry_key(bounded(registry), pin, FORMAL, now)
    env = legacy.strict_json(bounded(receipt))
    legacy.validate(env, legacy.SCHEMA)
    claim = env["claim"]
    require((claim["approver_id"],claim["source_reference"],claim["public_key_sha256"])==(key["subject"],key["source_reference"],key["public_key_sha256"]),"APPROVER_BINDING")
    require(timestamp(key["not_before"])<=timestamp(claim["approved_at"])<=now,"APPROVAL_TIME")
    amount = claim["budget"]
    require(amount["trycompile_temporary_mj_step"]<=amount["xml_isolated_build_attempts"],"BUDGET")
    legacy.verify_signature(bytes.fromhex(key["public_key_hex"]),legacy.canonical(claim),bytes.fromhex(env["signature_hex"]))
    return "RECEIPT_VERIFIED_REVIEW_ONLY"

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--receipt",type=Path)
    parser.add_argument("--registry",type=Path)
    parser.add_argument("--independently-pinned-registry-sha256")
    args=parser.parse_args()
    try:
        status=review_approval(args.receipt,args.registry,args.independently_pinned_registry_sha256,datetime.now(timezone.utc))
    except (ValueError,OSError,TypeError,KeyError,ImportError,RecursionError,OverflowError) as exc:
        status=str(exc)
    print(json.dumps({"review_status":status,"execution":"DENY","effective_budget":0}))
    return 3
if __name__=="__main__":
    raise SystemExit(main())
