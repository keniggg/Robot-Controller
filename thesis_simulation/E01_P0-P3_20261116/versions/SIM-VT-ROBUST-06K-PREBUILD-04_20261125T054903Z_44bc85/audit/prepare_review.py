"""Build a compact, Windows-portable review inventory from the finished evidence tree."""
from pathlib import Path
import json
R=Path(__file__).resolve().parents[1]
names={"audit/portable_verify.py","audit/readback.py","audit/SCOPE.json","admission/decision.py","admission/execution_lock.py",
       "historical_failure_reconciliation/CASE_19_EVIDENCE.json","historical_failure_reconciliation/HISTORICAL_AUDIT_RECEIPT.json",
       "historical_failure_reconciliation/FAULT_EVIDENCE_INDEX.csv","source/PARENT_INPUTS.json",
       "trust_domains/current_binding_review.json","trust_domains/historical_release_check.json",
       "off_guest_witness/OFF_GUEST_WITNESS_API.json","off_guest_witness/OFF_GUEST_WITNESS_STATE_MACHINE.json",
       "integration/accepted_timeline.csv","integration/qualification/initial_harness_status.json","sdk_coverage/INTEGRATOR_ENTRYPOINT_AUDIT.csv"}
for part in ["reports","admission","figures","fault_injection","anti_rollback","historical_failure_reconciliation/case_19_originals"]:
    for f in (R/part).rglob("*"):
        if f.is_file():names.add(f.relative_to(R).as_posix())
for d in ["off_guest_witness","sdk_coverage","integration","historical_failure_reconciliation","trust_domains"]:
    for f in (R/d).glob("*.md"):names.add(f.relative_to(R).as_posix())
for name in ["trust_domains/KEY_BINDING_AUDIT.csv","trust_domains/SIGNATURE_DOMAIN_TESTS.csv","integration/tests.json","off_guest_witness/tests.json","off_guest_witness/OFF_GUEST_WITNESS_TESTS.csv"]:
    names.add(name)
for d in ("counter_integration","persistent_ledger","parent_supervisor","observer"):
    for f in (R/d).glob("*.json"):names.add(f.relative_to(R).as_posix())
for r in json.loads((R/"fault_injection/QUALIFICATION_RESULTS.json").read_text())["cases"]:
    names.add(r["raw"])
# Retain compact public-only signature replay materials. Larger worker directories are in the full handoff.
for f in (R/"integration").glob("*public*"):
    if f.is_file():names.add(f.relative_to(R).as_posix())
    elif f.is_dir():
        for k in f.rglob("*"):
            if k.is_file() and k.suffix in (".csv",".json",".jsonl",".py",".sqlite") and k.stat().st_size<300000:
                names.add(k.relative_to(R).as_posix())
names.add("off_guest_witness/off_guest_witness_verifier.py")
for case in (5,16):
    base=f"off_guest_witness/raw/pin_proof_{case:02d}/case_{case}/"
    for part in ("service_public_pin.json","result.json","service/witness.sqlite"):names.add(base+part)
assert all((R/n).is_file() for n in names),sorted(n for n in names if not (R/n).is_file())
(R/"audit/review_members.json").write_text(json.dumps(sorted(names),ensure_ascii=False,indent=2)+"\n")
print(len(names))
