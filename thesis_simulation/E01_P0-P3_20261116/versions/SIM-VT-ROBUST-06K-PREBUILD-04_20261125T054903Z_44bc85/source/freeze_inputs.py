"""Record byte identity of specifically used baselines without loading any model."""
from pathlib import Path
import csv, hashlib,json
R=Path(__file__).resolve().parents[1]; V=R.parent
sources={
 "SIM-VT-ROBUST-06K-PREBUILD-03_20261125T052512Z_20c997": ["persistent_ledger/transaction.py","persistent_ledger/test_transactions.py","parent_supervisor/supervisor.py","counter_integration/native_counter.py","observer/service.py","witness/deployment.json","prebuild_final_gate.py","counter_integration/sdk_zero_only/receipt.json","source/approval/APPROVAL_STATUS.json","source/approval/review/receipt_review.py","source/approval/APPROVAL_RECEIPT_SCHEMA.json","source/approval/review/execution_lock.py","audit/portable_verify.py","audit/seal.py"],
 "SIM-VT-ROBUST-06K-PREBUILD-02_20261125T045822Z_a27c29":["APPROVAL_RECEIPT_STATUS.json","BUILD_TOOLCHAIN_IDENTITY.json","ISOLATION_FINAL_CHECK.json","TRYCOMPILE_COUNTER_AUDIT.md"],
 "SIM-VT-ROBUST-06K-APPROVAL_20261125T043209Z_e720da":["APPROVAL_STATUS.json","EXECUTION_LOCK_STATUS.json","APPROVAL_RECEIPT_SCHEMA.json","review/receipt_review.py","review/execution_lock.py"],
}
rows=[]
for parent,names in sources.items():
 d=V/parent; ix={n:h for h,n in [s.split("  ",1) for s in (d/"SHA256SUMS").read_text().splitlines()]}
 for n in names:
    p=d/n; data=p.read_bytes(); digest=hashlib.sha256(data).hexdigest()
    if digest!=ix[n]: raise RuntimeError(str(p))
    rows.append({"version":parent,"member":n,"bytes":len(data),"sha256":digest,"matches_sealed":True})
for a,b in [("source/approval/review/receipt_review.py","trust_domains/legacy/review/receipt_review.py"),("source/approval/APPROVAL_RECEIPT_SCHEMA.json","trust_domains/legacy/APPROVAL_RECEIPT_SCHEMA.json"),("source/approval/review/execution_lock.py","admission/execution_lock.py"),("audit/portable_verify.py","audit/portable_verify.py"),("audit/seal.py","audit/seal.py")]:
 if (V/list(sources)[0]/a).read_bytes()!=(R/b).read_bytes():raise RuntimeError(b)
(R/"source/PARENT_INPUTS.json").write_text(json.dumps(rows,ensure_ascii=False,indent=2)+"\n")
print(len(rows))
