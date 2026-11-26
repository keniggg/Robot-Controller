"""Read-only projection of primary test receipts into the technical tables."""
import csv
import hashlib
import json
from pathlib import Path

root=Path(__file__).resolve().parents[1]
normal=root/'tests/runtime_normal/ledger/by_trial/NORMAL'
events=[json.loads(line) for line in (normal/'events.jsonl').read_text().splitlines()]
with (root/'pre_step_transaction/software_sequence.csv').open('x',newline='') as f:
    out=csv.writer(f)
    out.writerow(['seq','event','worker_monotonic_ns','relative_ns','sha256','evidence_class'])
    for row in events:
        out.writerow([row['seq'],row['event'],row['monotonic_ns'],
                      row['monotonic_ns']-events[0]['monotonic_ns'],row['sha256'],row['mode']])
summary=json.loads((root/'tests/runtime_results.json').read_bytes())
with (root/'tests/runtime_matrix.csv').open('x',newline='') as f:
    out=csv.writer(f)
    out.writerow(['test_id','test_name','matches_expected','evidence_class','primary_receipt','receipt_sha256'])
    for row in summary['tests']:
        evidence=Path(row['case_path'])/'TEST_RECEIPT.json'
        out.writerow([row['test_id'],row['name'],row['passed'],row['mode'],str(evidence),
                      hashlib.sha256((root/evidence).read_bytes()).hexdigest()])
