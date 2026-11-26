"""Offline Windows/Linux verification for the independently re-run public-key-preserved cases."""
import json
import sqlite3
import sys
from pathlib import Path
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R))
from off_guest_witness.off_guest_witness_verifier import TEST,ZERO,verify,verify_chain

def main():
    out=[]
    for case in (5,16):
        d=R/"off_guest_witness/raw"/("pin_proof_%02d"%case)/("case_"+str(case))
        pub=json.loads((d/"service_public_pin.json").read_text(encoding="utf8"))
        evidence=json.loads((d/"result.json").read_text(encoding="utf8"))["evidence"]
        receipts=evidence["external_receipts"]
        assert pub["domain"]==TEST and len(receipts)==1
        seq,tip=verify_chain(receipts,0,ZERO,pub)
        head=next(t["detail"] for t in evidence["steps"] if t["event"]=="SIGNED_EXTERNAL_HEAD")
        verify(head,pub,"HEAD",now=False)
        assert head["current_event_hash"]==head["reservation_hash"]==tip and head["sequence"]==seq==1
        assert head["client_challenge"]!=receipts[0]["client_challenge"] and head["binding_digest"]==receipts[0]["binding_digest"]
        with sqlite3.connect((d/"service/witness.sqlite").resolve().as_uri()+"?mode=ro",uri=True) as s:
            rows=s.execute("select seq,hash,receipt from reservations").fetchall()
        assert len(rows)==1 and rows[0][:2]==(seq,tip) and json.loads(rows[0][2])==receipts[0]
        out.append({"case":case,"public_key_sha256":pub["key_fingerprint"],"head":tip,
                    "verified":["signed_RESERVATION","signed_fresh_HEAD","SQLite_exact_receipt"],
                    "scope":"offline authentic fixture bytes; TTL not evaluated as a live authorization",
                    "retry_denial":"unsigned transport denial; independently checked durable claim",
                    "pid_before":evidence["earlier_parent"],"pid_after":evidence["new_parent"]})
    return out
if __name__=="__main__":print(json.dumps(main(),ensure_ascii=False,indent=2))
