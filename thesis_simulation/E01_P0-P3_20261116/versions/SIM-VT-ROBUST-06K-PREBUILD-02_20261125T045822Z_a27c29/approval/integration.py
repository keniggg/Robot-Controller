"""Read-only approval boundary. Passing a receipt is optional, dispatch is absent."""
import argparse
import hashlib
import io
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
PARENT_LEDGER = "b2d5ac84eb28e798380020ce9f3eb7393b9dfae9a7f5ca4e69f27c15368a758a"

def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def inspect(receipt=None, trust_record=None, trusted_hash=None):
    ledger = HERE / "parent_SHA256SUMS"
    if digest(ledger) != PARENT_LEDGER:
        raise ValueError("APPROVAL_LEDGER_IDENTITY")
    pins = {line[66:]:line[:64] for line in ledger.read_text().splitlines()}
    for name in ("APPROVAL_RECEIPT_SCHEMA.json", "review/receipt_review.py", "review/execution_lock.py",
                 "APPROVAL_STATUS.json", "BUILD_STEP_BUDGET_REQUEST.md", "tests/lock_tests.json","EXECUTION_LOCK_STATUS.json"):
        if digest(HERE/name) != pins[name]:
            raise ValueError("APPROVAL_MEMBER_IDENTITY:"+name)
    sys.path.insert(0, str(HERE/"review"))
    import receipt_review
    before = json.loads((HERE/"APPROVAL_STATUS.json").read_bytes())
    prior_tests=json.loads((HERE/"tests/lock_tests.json").read_bytes())
    if prior_tests["passed"]!=28 or prior_tests["total"]!=28 or any(before["effective_budget"].values()):
        raise ValueError("PARENT_DISPOSITION")
    class Snapshot:
        def __init__(self, raw):
            self.raw = raw
        def exists(self):
            return True
        def open(self, mode):
            if mode != "rb":
                raise ValueError("READ_ONLY_RECEIPT")
            return io.BytesIO(self.raw)

    snapshot = Snapshot(receipt_review.read_doc(receipt)) if receipt and receipt.is_file() else None
    if receipt and receipt.exists() and snapshot is None:
        raise ValueError("RECEIPT_NOT_REGULAR_FILE")
    status = receipt_review.review(snapshot,trust_record,trusted_hash)
    # A correct signed claim would be reported to a separate reviewer. This executable has no runner.
    claim = None
    if status=="SIGNATURE_MATCHES_SUPPLIED_TRUST_RECORD":
        claim=receipt_review.strict_json(snapshot.raw)["claim"]
    schema = receipt_review.SCHEMA["properties"]["claim"]["properties"]
    return {"schema":"06K-PREBUILD-02/approval/v1","request_id":schema["request_id"]["const"],"review_status":status,
            "received_receipt_sha256":hashlib.sha256(snapshot.raw).hexdigest() if snapshot is not None else None,
            "independently_reviewable_claim":claim,"approver_id":claim["approver_id"] if claim else None,
            "approved_at":claim["approved_at"] if claim else None,"official_key_sha256":claim["public_key_sha256"] if claim else None,
            "approval_time_basis":claim["time_basis"] if claim else None,"requested_budget":before["requested_budget"],
            "effective_budget":before["effective_budget"],"source_recipe_sha256":schema["source_recipe_sha256"]["const"],
            "xml_sha256":schema["xml_sha256"]["const"],"request_sha256":schema["request_sha256"]["const"],
            "production_authority":"NO_BOUND_KEY_SUPPLIED" if not claim else "SIGNED_AGAINST_EXTERNALLY_SUPPLIED_PIN",
            "old_28_tests":{"verified_receipt_sha256":pins["tests/lock_tests.json"],"passed":28,"rerun":0},
            "receipt_search_repeated":False,"execution_enabled":False,"motion_permission":False}

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--receipt",type=Path);parser.add_argument("--trust-record",type=Path)
    parser.add_argument("--trusted-record-sha256")
    args=parser.parse_args()
    try:
        result=inspect(args.receipt,args.trust_record,args.trusted_record_sha256)
    except (ValueError,OSError,TypeError,ImportError,RecursionError) as exc:
        result={"review_status":"REJECTED","reason":str(exc),"execution_enabled":False}
    print(json.dumps(result,indent=2,ensure_ascii=False))
    raise SystemExit(0 if result["review_status"]=="SIGNATURE_MATCHES_SUPPLIED_TRUST_RECORD" else 3)
