"""Seal already-closed output bytes. The producer, budget approvals and model loaders are outside this module."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import stat

RECIPE="d28436891d0ddc58f9aacde6da8480ae21de3d621396bfc4f017a732bd11ca32"
REQUEST="06K-ba3d6e-build-01"
SYNTHETIC="SYNTHETIC_BYTES_ONLY"
BUILT="POST_BUILD_CUSTODY_ONLY"
DIGEST=re.compile("[0-9a-f]{64}")
def identity(s):
    return {k:getattr(s,"st_"+k) for k in ("dev","ino","size","mtime_ns","ctime_ns","nlink")}
def write_record(directory,name,record):
    with (directory/name).open("x",encoding="utf-8") as f:
        f.write(json.dumps(record,ensure_ascii=False,indent=2)+"\n")
        f.flush();os.fsync(f.fileno())
    sync_directory(directory)
def sync_directory(directory):
    fd=os.open(directory,os.O_DIRECTORY|os.O_RDONLY)
    try:os.fsync(fd)
    finally:os.close(fd)
def run(quarantine,attempt,claim,expected_claim_sha256,fixture=False):
    # The destination parent is a private supervisor-owned directory; each attempt name is exclusive.
    attempt=Path(attempt)
    attempt.mkdir(mode=0o700)
    sync_directory(attempt.parent)
    try:
        raw=Path(claim).read_bytes()
        write_record(attempt,"reservation.json",{"schema":"06K/output-reservation/v1","expected_claim_sha256":expected_claim_sha256,
                                                "claim_sha256":hashlib.sha256(raw).hexdigest(),"retry":False})
        with (attempt/"raw_claim.json").open("xb") as f:
            f.write(raw);f.flush();os.fsync(f.fileno())
        if hashlib.sha256(raw).hexdigest()!=expected_claim_sha256:raise ValueError("CLAIM_DIGEST_MISMATCH")
        def distinct(pairs):
            if len(dict(pairs))!=len(pairs):raise ValueError("DUPLICATE_FIELD")
            return dict(pairs)
        binding=json.loads(raw,object_pairs_hook=distinct)
        name="fixture.payload" if fixture else "quarantine.mjb"
        if (binding["schema"]!="06K/closed-output/v1" or binding["request_id"]!=REQUEST
                or binding["source_recipe_sha256"]!=RECIPE or binding["name"]!=name
                or binding["scope"]!=(SYNTHETIC if fixture else BUILT)):
            raise ValueError("OUTPUT_CONTEXT")
        if not isinstance(binding["build_id"],str) or not binding["build_id"].strip() or not DIGEST.fullmatch(binding["sha256"]):
            raise ValueError("OUTPUT_IDENTITY_MISSING")
        expected=binding["file_identity"]
        if set(expected)!={"dev","ino","size","mtime_ns","ctime_ns","nlink"} or any(type(v) is not int for v in expected.values()) or expected["size"]<=0 or expected["nlink"]!=1:
            raise ValueError("FILE_IDENTITY_MISSING")
        if set(binding["directory_identity"])!={"dev","ino"}: raise ValueError("DIRECTORY_IDENTITY_MISSING")
        qfd=os.open(quarantine,os.O_RDONLY|os.O_DIRECTORY|os.O_NOFOLLOW)
        try:
            ds=os.fstat(qfd)
            if {"dev":ds.st_dev,"ino":ds.st_ino}!=binding["directory_identity"]:raise ValueError("WRONG_QUARANTINE")
            fd=os.open(name,os.O_RDONLY|os.O_NOFOLLOW|os.O_NONBLOCK,dir_fd=qfd)
            with os.fdopen(fd,'rb') as src:
                fs=os.fstat(src.fileno())
                if not stat.S_ISREG(fs.st_mode) or identity(fs)!=expected:raise ValueError("OUTPUT_FILE_REPLACED")
                d=hashlib.sha256()
                out=attempt/"received.bytes"
                with out.open("xb") as dst:
                    for chunk in iter(lambda:src.read(1024*1024),b""):
                        d.update(chunk);dst.write(chunk)
                    dst.flush();os.fsync(dst.fileno())
                if identity(os.fstat(src.fileno()))!=expected or identity(os.stat(name,dir_fd=qfd,follow_symlinks=False))!=expected:
                    raise ValueError("OUTPUT_CHANGED_DURING_READ")
        finally:os.close(qfd)
        with out.open("rb") as check:
            second=hashlib.sha256()
            for block in iter(lambda:check.read(1024*1024),b""):second.update(block)
        if d.hexdigest()!=binding["sha256"] or second.digest()!=d.digest() or out.stat().st_size!=expected["size"]:
            raise ValueError("OUTPUT_DIGEST_MISMATCH")
        receipt={"status":"BYTE_CUSTODY_VERIFIED","scope":binding["scope"],"build_id":binding["build_id"],
                 "bytes":expected["size"],"sha256":d.hexdigest(),"independently_reread_sha256":second.hexdigest(),
                 "claim_sha256":expected_claim_sha256,"model_validated":False,"motion_permission":False}
    except (OSError,ValueError,TypeError,KeyError,AttributeError) as exc:
        receipt={"status":"REJECTED","reason":str(exc),"retry":False,"motion_permission":False}
    write_record(attempt,"receipt.json",receipt)
    return receipt

if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    for arg in ("quarantine","attempt","claim"):ap.add_argument("--"+arg,type=Path,required=True)
    ap.add_argument("--expected-claim-sha256",required=True)
    args=ap.parse_args()
    try:result=run(args.quarantine,args.attempt,args.claim,args.expected_claim_sha256)
    except FileExistsError:result={"status":"REJECTED","reason":"ALREADY_ATTEMPTED","retry":False}
    print(json.dumps(result))
    raise SystemExit(0 if result["status"]=="BYTE_CUSTODY_VERIFIED" else 3)
