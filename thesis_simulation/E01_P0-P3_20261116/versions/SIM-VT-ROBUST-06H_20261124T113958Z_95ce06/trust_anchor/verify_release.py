"""Portable candidate-manifest signature verification with an externally supplied key fingerprint."""
import argparse,json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from trust_anchor.codec import *
def verify_release(manifest,signature,public,pinned):
    raw=Path(manifest).read_bytes();key=Path(public).read_bytes()
    signed=verify(read_json(Path(signature).read_bytes()),key,pinned,RELEASE)
    must(signed==dict(domain=RELEASE,manifest_sha256=sha(raw),purpose='RELEASE_EVIDENCE_ONLY'),'signed manifest bytes or purpose mismatch')
    return {'ok':True,'domain':RELEASE,'manifest_sha256':sha(raw),'public_sha256':pinned,'scope':'release evidence only','verified_execution_tickets':0}
if __name__=='__main__':
    a=argparse.ArgumentParser();a.add_argument('manifest');a.add_argument('signature');a.add_argument('public');a.add_argument('--expected-public-sha256',required=True);v=a.parse_args()
    print(json.dumps(verify_release(v.manifest,v.signature,v.public,v.expected_public_sha256),indent=2))
