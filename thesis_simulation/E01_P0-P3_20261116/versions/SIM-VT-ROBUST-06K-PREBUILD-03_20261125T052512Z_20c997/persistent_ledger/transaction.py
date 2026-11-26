"""One-shot software fixture. Does not grant any MuJoCo budget."""
import hashlib
import json
import os
import select
import sqlite3
import subprocess
import sys
import time
from pathlib import Path
from observer.protocol import DOMAIN, FINAL, ZERO, canonical, digest, process_identity, verify_event

SERVICE=Path(__file__).resolve().parents[1]/"observer"/"service.py"

def durable_create(path, obj):
    fd=os.open(str(path),os.O_WRONLY|os.O_CREAT|os.O_EXCL|os.O_NOFOLLOW,0o600)
    with os.fdopen(fd,"wb") as f:
        f.write(canonical(obj)+b"\n");f.flush();os.fsync(f.fileno())
    d=os.open(str(path.parent),os.O_RDONLY|os.O_DIRECTORY)
    try: os.fsync(d)
    finally: os.close(d)

def witness_events(witness_dir,trial_id):
    db=Path(witness_dir)/"witness.sqlite"
    if not db.is_file(): raise RuntimeError("WITNESS_STORE_MISSING")
    with sqlite3.connect(db.resolve().as_uri()+"?mode=ro",uri=True) as s:
        return [json.loads(r[0]) for r in s.execute(
          "SELECT receipt FROM events WHERE trial=? ORDER BY seq",(trial_id,))]

def local_name(trial_id):
    return hashlib.sha256(trial_id.encode()).hexdigest()

def reconcile(ledger_dir,witness_dir,trial_id):
    root=Path(ledger_dir)/local_name(trial_id)
    events=witness_events(witness_dir,trial_id)
    if not events: raise RuntimeError("NO_WITNESSED_TRIAL")
    prev=ZERO
    local=sorted(root.glob("*.committed.json"))
    if len(local)!=len(events): raise RuntimeError("LOCAL_WITNESS_LENGTH_MISMATCH")
    if len(list(root.glob("*.intent.json")))!=len(events):
        raise RuntimeError("LOCAL_INTENT_LENGTH_MISMATCH")
    for seq,(file,event) in enumerate(zip(local,events),1):
        verify_event(event,events[0]["public_key_hex"],seq,prev)
        if json.loads(file.read_bytes())!=event: raise RuntimeError("LOCAL_RECEIPT_MISMATCH")
        intent=json.loads((root/("%04d.intent.json"%seq)).read_bytes())
        if (intent["previous"],intent["payload"],intent["kind"])!=(prev,event["payload"],event["kind"]):
            raise RuntimeError("LOCAL_INTENT_MISMATCH")
        prev=event["current_event_hash"]
    return {"count":len(events),"tip":prev,"kind":events[-1]["kind"],"domain":DOMAIN}

class FixtureTransaction:
    def __init__(self,ledger_dir,witness_dir,request_id,trial_id,nonce,bindings):
        for name in (request_id,trial_id,nonce):
            if not isinstance(name,str) or not name or len(name)>512: raise ValueError("INVALID_ID")
        self.witness_dir=Path(witness_dir).resolve()
        self.ledger_dir=Path(ledger_dir).resolve()
        self.ledger_dir.mkdir(parents=True,exist_ok=True)
        if self.witness_dir==self.ledger_dir: raise ValueError("SAME_STORE")
        self.directory=self.ledger_dir/local_name(trial_id)
        try: self.directory.mkdir(mode=0o700)
        except FileExistsError: raise RuntimeError("DUPLICATE_TRIAL_OR_PARTIAL")
        dx=os.open(str(self.ledger_dir),os.O_RDONLY|os.O_DIRECTORY)
        try: os.fsync(dx)
        finally: os.close(dx)
        self.owner=process_identity(); self.headers=dict(request_id=request_id,trial_id=trial_id,nonce=nonce)
        self.events=[]; self.broken=False; self.pending=None
        self.proc=subprocess.Popen([sys.executable,"-B",str(SERVICE),str(self.witness_dir)],
                   stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,
                   bufsize=0,start_new_session=True,close_fds=True)
        try:
            hello=self._read()
            if hello.get("domain")!=DOMAIN or hello["observer_identity"]!=process_identity(self.proc.pid):
                raise RuntimeError("OBSERVER_IDENTITY_MISMATCH")
            self.public=hello["hello"]; self.observer=hello["observer_identity"]
            self.record("REQUEST",{"bindings":bindings,"build_test_limit":1,"step_test_limit":1,
                    "formal_budget":0})
        except BaseException:
            self._disconnect(); raise
    def _read(self):
        deadline=time.monotonic()+5
        line=bytearray()
        while not line.endswith(b"\n"):
            remaining=deadline-time.monotonic()
            if remaining<=0 or not select.select([self.proc.stdout],[],[],remaining)[0]:
                raise RuntimeError("OBSERVER_TIMEOUT")
            chunk=os.read(self.proc.stdout.fileno(),65536)
            if not chunk:raise RuntimeError("OBSERVER_LOST")
            line.extend(chunk)
            if len(line)>2**20:raise RuntimeError("OBSERVER_MESSAGE_TOO_LARGE")
        msg=json.loads(line)
        if "error" in msg: raise RuntimeError(msg["error"])
        return msg
    def record(self,kind,payload=None):
        if process_identity()!=self.owner: raise RuntimeError("PARENT_IDENTITY_MISMATCH")
        if self.broken or (self.events and self.events[-1]["kind"] in FINAL):
            raise RuntimeError("PERMANENTLY_CLOSED")
        seq=len(self.events)+1; previous=self.events[-1]["current_event_hash"] if self.events else ZERO
        msg=dict(kind=kind,payload={} if payload is None else payload,sequence=seq,
                 previous=previous,headers=self.headers)
        self.pending=kind
        try:
            if self.events:
                check=reconcile(self.ledger_dir,self.witness_dir,self.headers["trial_id"])
                if check["tip"]!=previous: raise RuntimeError("DURABLE_TIP_MISMATCH")
            durable_create(self.directory/("%04d.intent.json"%seq),msg)
            self.proc.stdin.write(canonical(msg)+b"\n")
            event=self._read()["event"]
            verify_event(event,self.public,seq,previous)
            if (event["kind"]!=kind or event["payload"]!=msg["payload"] or
                event["observer_identity"]!=self.observer or event["process_identity"]!=self.owner or
                any(event[k]!=v for k,v in self.headers.items())):
                raise RuntimeError("OBSERVER_BINDING_MISMATCH")
            durable_create(self.directory/("%04d.committed.json"%seq),event)
            self.events.append(event);self.pending=None
            return event
        except BaseException as e:
            self.broken=True
            self.failure=str(e)
            self._disconnect()
            raise
    def _disconnect(self):
        if self.proc.stdin and not self.proc.stdin.closed: self.proc.stdin.close()
        try: self.proc.wait(timeout=2)
        except subprocess.TimeoutExpired:
            self.proc.kill();self.proc.wait(timeout=2)
        if self.proc.stdout and not self.proc.stdout.closed: self.proc.stdout.close()
    def close_fault(self,reason):
        if process_identity()!=self.owner: raise RuntimeError("PARENT_IDENTITY_MISMATCH")
        last=self.events[-1]["kind"] if self.events else None
        unknown=last=="STEP_ENTRY" or self.pending in ("STEP_ENTRY","STEP_RETURN")
        outcome="OUTCOME_UNKNOWN" if unknown else "PERMANENTLY_CLOSED"
        if not self.broken and last not in FINAL and last is not None:
            kind="TIMEOUT" if "TIMEOUT" in str(reason).upper() else "FAULT"
            try: self.record(kind,{"reason":str(reason),"outcome":outcome,"automatic_retry":False})
            except Exception: pass
        if self.broken:
            try: durable_create(self.directory/"fault.json",{"reason":str(reason),"outcome":outcome,
                                 "automatic_retry":False,"last_acknowledged":last,"pending":self.pending})
            except OSError: pass
        return {"outcome":outcome,"automatic_retry":False}
    def shutdown(self):
        if process_identity()!=self.owner: raise RuntimeError("PARENT_IDENTITY_MISMATCH")
        if not self.broken and self.events and self.events[-1]["kind"] not in FINAL:
            self.close_fault("CALLER_SHUTDOWN")
        self._disconnect()
