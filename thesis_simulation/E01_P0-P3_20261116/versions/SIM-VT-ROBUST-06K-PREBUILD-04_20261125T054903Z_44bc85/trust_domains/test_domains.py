"""Reproducible software-domain test runner. A single ephemeral TEST_SIGNING key is never exported."""
import copy
import csv
import json
from pathlib import Path
from datetime import datetime,timezone
from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey
import domain_review as d

def run(dest):
    dest.mkdir(exist_ok=False,parents=True)
    key=Ed25519PrivateKey.generate()
    pub=key.public_key().public_bytes(serialization.Encoding.Raw,serialization.PublicFormat.Raw)
    t=datetime(2026,11,24,12,tzinfo=timezone.utc)  # fixed synthetic clock
    entry=dict(domain="TEST_SIGNING",key_id="fixture-only",role="software_tester",signed_object="fixture_attestation",
        subject="software fixture",source_reference="test-process",public_key_hex=pub.hex(),public_key_sha256=d.sha(pub),
        not_before="2026-11-23T00:00:00Z",expires_at="2026-11-26T00:00:00Z",status="ACTIVE",revocation_reference="fixture-list")
    base=dict(schema="PREBUILD04-PUBLIC-REGISTRY/v1",request_id=d.REQUEST,as_of=entry["not_before"],refresh_by=entry["expires_at"],bindings=[entry])
    transcript=d.sha(b"budget equals zero")
    original=dict(domain="TEST_SIGNING",request_id=d.REQUEST,key_id=entry["key_id"],object="fixture_attestation",transcript_sha256=transcript)
    signature=key.sign(b"PREBUILD04-TEST-ATTESTATION\x00"+d.legacy.canonical(original)).hex()
    cases=[
        ("valid signed fixture","OK"),("missing production pin","TRUST_SOURCE_UNBOUND"),("production signer absent","TRUST_SOURCE_UNBOUND"),
        ("registry pin mismatch","REGISTRY_DIGEST"),("revoked key","KEY_REVOKED"),("expired key","KEY_EXPIRED_OR_FUTURE"),
        ("future key","KEY_EXPIRED_OR_FUTURE"),("stale revocation record","REGISTRY_STALE_OR_FUTURE"),
        ("fingerprint mismatch","KEY_DIGEST"),("same key in two domains","CROSS_DOMAIN_KEY_REUSE"),
        ("wrong signer role","DOMAIN_POLICY"),("signature altered","INVALID_SIGNATURE"),("wrong transcript","TRANSCRIPT_MISMATCH"),
        ("test envelope submitted to formal domain","PROBE_DOMAIN"),("missing off-guest key","TRUST_SOURCE_UNBOUND"),
        ("unknown request","REGISTRY_SCOPE"),("missing approval receipt","NOT_FOUND"),("test assertion uses release purpose","PROBE_CLAIM")]
    rows=[]
    for i,(case,expected) in enumerate(cases,1):
        reg=copy.deepcopy(base); b=reg["bindings"][0]
        env={"claim":copy.deepcopy(original),"signature_hex":signature}
        role="TEST_SIGNING"; domain=role; expected_transcript=transcript
        if i==3: role=d.FORMAL
        if i==5:b["status"]="REVOKED"
        if i==6:b["expires_at"]="2026-11-24T00:00:00Z"
        if i==7:b["not_before"]="2026-11-25T00:00:00Z"
        if i==8:reg["refresh_by"]="2026-11-24T00:00:00Z"
        if i==9:b["public_key_sha256"]="f"*64
        if i==10:reg["bindings"].append(dict(b,domain="RELEASE_CANDIDATE",key_id="other-id",role="release_reviewer",signed_object="candidate_manifest"))
        if i==11:b["role"]="independent_build_approver"
        if i==12:env["signature_hex"]=("00" if signature[:2]!="00" else "01")+signature[2:]
        if i==13:expected_transcript=d.sha(b"other")
        if i==14:domain=d.FORMAL
        if i==15:role="OFF_GUEST_WITNESS"
        if i==16:reg["request_id"]="other"
        if i==18:env["claim"]["object"]="candidate_manifest"
        raw=d.legacy.canonical(reg);pin=None if i==2 else ("f"*64 if i==4 else d.sha(raw))
        try:
            if i==17:
                observed=d.review_approval(None,None,None,t)
            else:
                k=d.registry_key(raw,pin,role,t)
                d.verify_probe(env,k,domain,expected_transcript);observed="OK"
        except ValueError as exc:
            observed=str(exc)
        name=f"T{i:02d}"
        evidence=dict(id=name,name=case,expected=expected,observed=observed,passed=observed==expected,
            mock_clock_utc=t.isoformat(),registry=reg,review_pin=pin,lookup_domain=role,expected_domain=domain,
            envelope=env,expected_transcript=expected_transcript,formal_budget=0,scope="TEST_SIGNING_SOFTWARE_ONLY")
        path=dest/(name+".json"); path.write_text(json.dumps(evidence,indent=2)+"\n")
        rows.append([name,case,expected,observed,observed==expected,"trust_domains/raw/"+path.name,d.sha(path.read_bytes())])
    with (dest.parent/"SIGNATURE_DOMAIN_TESTS.csv").open("x",newline="") as out:
        w=csv.writer(out);w.writerow(["id","name","expected","observed","passed","raw","sha256"]);w.writerows(rows)
    if not all(row[4] for row in rows): raise RuntimeError([r for r in rows if not r[4]])
    print(f"{len(rows)} signature domain cases passed")
if __name__=="__main__":
    import argparse
    parser=argparse.ArgumentParser();parser.add_argument("new_raw_dir",type=Path);run(parser.parse_args().new_raw_dir)
