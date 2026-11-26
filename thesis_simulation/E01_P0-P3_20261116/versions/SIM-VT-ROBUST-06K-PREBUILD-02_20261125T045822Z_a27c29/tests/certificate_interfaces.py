"""Exercise the distinct role contracts. These synthetic missing-input probes cannot qualify a build."""
import hashlib
import json
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'certificates'))
from check_binding import check

rows=json.loads((root/'certificates/binding_contracts.json').read_bytes())
out=[]
with TemporaryDirectory() as directory:
    work=Path(directory)
    claim_file=work/'fixture.json'
    for row in rows:
        claim=dict(schema='06K/rebinding/v1',build_id='SYNTHETIC_UNBOUND',item_id=row['id'],
                   scope='REAL_POST_BUILD_EVIDENCE',historical_sha256=row['historical_sha256'],artifacts={})
        # Only the interface envelope is exercised. No model artifact or signature is supplied.
        data=json.dumps(claim).encode()
        claim_file.write_bytes(data)
        try:
            check(work,claim_file,hashlib.sha256(data).hexdigest(),row['id'],claim['build_id'])
        except ValueError as exc:
            if str(exc)!='MISSING_OR_EXTRA_ROLE':
                raise
            out.append(dict(id=row['id'],required_roles=row['new_artifact_roles'],reason=str(exc)))
        else:
            raise AssertionError('missing roles incorrectly accepted')
if len(out)!=14:
    raise AssertionError('incomplete contract coverage')
print(json.dumps(dict(scope='synthetic empty input envelopes',count=len(out),rejected=out,model_calls=0),indent=2))
