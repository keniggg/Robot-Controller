"""Offline receipt review. This program never grants a run or loads a model."""
import argparse
import hashlib
import json
import re
import sys
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCHEMA = json.loads((ROOT / "APPROVAL_RECEIPT_SCHEMA.json").read_text(encoding="utf-8"))
EXCLUDED_KEYS = {
    "2f9edc7d660b270efa74136efb52cbd4b54c15313e6b90059f8013ab33b77a08",
    "d437ed6381ae11eecc553919ef8627899cd1ef49bd8e2b7c10f2d81fe3dc7dc6",
}

def strict_json(raw):
    def unique(pairs):
        out = {}
        for key, value in pairs:
            if key in out:
                raise ValueError("DUPLICATE_FIELD")
            out[key] = value
        return out
    def bad_constant(_):
        raise ValueError("NONFINITE_CONSTANT")
    return json.loads(raw.decode("utf-8"), object_pairs_hook=unique, parse_constant=bad_constant)

def validate(value, rule, name="receipt"):
    # Only the types and keywords in the frozen local document are consumed.
    kind = rule["type"]
    if kind == "object":
        if type(value) is not dict or set(value) != set(rule["required"]):
            raise ValueError("FIELDS:" + name)
        for k, subrule in rule["properties"].items():
            validate(value[k], subrule, name + "." + k)
    elif kind == "string":
        if not isinstance(value, str) or not (rule.get("minLength", 0) <= len(value) <= rule.get("maxLength", sys.maxsize)):
            raise ValueError("STRING:" + name)
        if "pattern" in rule and not re.search(rule["pattern"], value):
            raise ValueError("FORMAT:" + name)
        if "const" in rule and value != rule["const"]:
            raise ValueError("BINDING:" + name)
        if any(ord(char) < 32 or 0xD800 <= ord(char) <= 0xDFFF for char in value):
            raise ValueError("INVALID_CHARACTER:" + name)
    elif kind == "integer":
        if type(value) is not int or not rule["minimum"] <= value <= rule["maximum"]:
            raise ValueError("BUDGET:" + name)
    else:
        raise ValueError("UNSUPPORTED_LOCAL_SCHEMA_TYPE")

def canonical(payload):
    return json.dumps(payload, sort_keys=True, separators=(",", ":"), ensure_ascii=True, allow_nan=False).encode("ascii")

def verify_signature(public_key, message, signature):
    from cryptography.exceptions import InvalidSignature
    from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PublicKey
    try:
        Ed25519PublicKey.from_public_bytes(public_key).verify(signature, message)
    except InvalidSignature as exc:
        raise ValueError("INVALID_SIGNATURE") from exc

def read_doc(path):
    # Receipts and registry extracts are small JSON documents.
    with path.open("rb") as stream:
        raw = stream.read(65537)
    if len(raw) > 65536:
        raise ValueError("DOCUMENT_TOO_LARGE")
    return raw

def review(path, trust_path, trusted_hash):
    if path is None or not path.exists():
        return "NOT_FOUND"
    envelope = strict_json(read_doc(path))
    validate(envelope, SCHEMA)
    claim = envelope["claim"]
    when = datetime.fromisoformat(claim["approved_at"][:-1] + "+00:00")
    if when > datetime.now(timezone.utc):
        raise ValueError("FUTURE_APPROVAL")
    if claim["budget"]["trycompile_temporary_mj_step"] > claim["budget"]["xml_isolated_build_attempts"]:
        raise ValueError("TEMP_STEP_WITHOUT_BUILD")
    if claim["public_key_sha256"] in EXCLUDED_KEYS:
        raise ValueError("HISTORICAL_RELEASE_OR_TEST_WITNESS_KEY")
    if not trust_path or not trusted_hash:
        return "TRUST_SOURCE_UNBOUND"
    raw = read_doc(trust_path)
    if hashlib.sha256(raw).hexdigest() != trusted_hash:
        raise ValueError("TRUST_RECORD_DIGEST")
    trust = strict_json(raw)
    fields = {"approver_id", "source_reference", "domain", "request_id", "role", "public_key_hex"}
    if type(trust) is not dict or set(trust) != fields or trust["role"] != "independent_build_approver":
        raise ValueError("TRUST_RECORD_FIELDS_OR_ROLE")
    for key in ("approver_id", "source_reference", "domain", "request_id"):
        if claim[key] != trust[key]:
            raise ValueError("TRUST_RECORD_MISMATCH:" + key)
    if not isinstance(trust["public_key_hex"], str) or not re.fullmatch("[0-9a-f]{64}", trust["public_key_hex"]):
        raise ValueError("PUBLIC_KEY_ENCODING")
    pub = bytes.fromhex(trust["public_key_hex"])
    if hashlib.sha256(pub).hexdigest() != claim["public_key_sha256"]:
        raise ValueError("PUBLIC_KEY_MISMATCH")
    verify_signature(pub, canonical(claim), bytes.fromhex(envelope["signature_hex"]))
    return "SIGNATURE_MATCHES_SUPPLIED_TRUST_RECORD"

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--receipt", type=Path)
    p.add_argument("--trust-record",type=Path)
    p.add_argument("--trusted-record-sha256")
    args = p.parse_args()
    try:
        status = review(args.receipt, args.trust_record, args.trusted_record_sha256)
        reason = None
    except (ValueError, OSError, TypeError, RecursionError, ImportError) as exc:
        status, reason = "REJECTED", str(exc)
    print(json.dumps({"review_status":status,"reason":reason,"execution_enabled":False,
                      "effective_build_budget":0}, ensure_ascii=True))
    return 0 if status == "SIGNATURE_MATCHES_SUPPLIED_TRUST_RECORD" else 3
if __name__ == "__main__":
    raise SystemExit(main())
