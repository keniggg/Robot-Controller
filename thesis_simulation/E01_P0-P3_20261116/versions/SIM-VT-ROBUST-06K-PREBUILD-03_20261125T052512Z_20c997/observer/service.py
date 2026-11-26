"""Independent process. Only emits SOFTWARE_FIXTURE domain Ed25519 receipts."""
import fcntl
import json
import os
import sqlite3
import sys
import time
import uuid
from pathlib import Path
from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey
from protocol import DOMAIN, ORDER, FINAL, ZERO, canonical, digest, process_identity

def syncdir(p):
    f=os.open(str(p),os.O_RDONLY|os.O_DIRECTORY)
    try: os.fsync(f)
    finally: os.close(f)

def connect(root):
    root.mkdir(parents=True,exist_ok=True)
    with (root/"init.lock").open("a+b") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        db=root/"witness.sqlite"
        marker=root/"enrolled"
        if marker.exists() != db.exists():
            raise ValueError("WITNESS_STORE_INCOMPLETE")
        new=not db.exists()
        s=sqlite3.connect(str(db), timeout=3, isolation_level=None)
        s.execute("PRAGMA synchronous=FULL")
        if new:
            s.executescript("""BEGIN IMMEDIATE;
              CREATE TABLE claims(request TEXT UNIQUE,trial TEXT PRIMARY KEY,nonce TEXT UNIQUE);
              CREATE TABLE events(trial TEXT,seq INTEGER,kind TEXT,receipt TEXT,
                                  PRIMARY KEY(trial,seq));
              COMMIT;""")
            with marker.open("xb") as f:
                f.write(b"SOFTWARE_FIXTURE\n");f.flush();os.fsync(f.fileno())
            syncdir(root)
        return s

class Session:
    def __init__(self,root,owner):
        self.db=connect(root)
        self.owner=owner
        self.identity=process_identity()
        self.key=Ed25519PrivateKey.generate()
        self.public=self.key.public_key().public_bytes(serialization.Encoding.Raw,
                      serialization.PublicFormat.Raw).hex()
        self.headers=None
        self.last=None
        self.slot=None
    def append(self, msg):
        k=msg["kind"]; p=msg["payload"]; headers=msg["headers"]; last=self.last
        prev=last["current_event_hash"] if last else ZERO
        seq=last["sequence"]+1 if last else 1
        if msg["previous"]!=prev or msg["sequence"]!=seq:
            raise ValueError("WITNESS_HEAD_MISMATCH")
        if self.headers and headers!=self.headers: raise ValueError("IDENTITY_CHANGED")
        if k in FINAL-{"EXIT"}:
            if not last or last["kind"] in FINAL: raise ValueError("CLOSED")
        elif seq>len(ORDER) or k!=ORDER[seq-1]:
            raise ValueError("EVENT_ORDER")
        if not last and (k!="REQUEST" or not all(isinstance(v,str) and v for v in headers.values())):
            raise ValueError("REQUEST_INVALID")
        if k=="STEP_ENTRY" and not p.get("reservation_id"):
            raise ValueError("NO_STEP_RESERVATION")
        if k=="STEP_RETURN" and (self.slot is None or self.slot!=p.get("reservation_id")):
            raise ValueError("STEP_RESERVATION_MISMATCH")
        obj=dict(headers, domain=DOMAIN, kind=k, payload=p, sequence=seq,
                 previous_event_hash=prev, event_id=uuid.uuid4().hex,
                 monotonic_ns=time.monotonic_ns(),process_identity=self.owner,
                 observer_identity=self.identity,public_key_hex=self.public)
        obj["current_event_hash"]=digest(obj)
        obj["observer_signature"]=self.key.sign(DOMAIN.encode()+b"\0"+bytes.fromhex(obj["current_event_hash"])).hex()
        db=self.db
        db.execute("BEGIN IMMEDIATE")
        try:
            if k=="REQUEST":
                for field,col in (("trial_id","trial"),("nonce","nonce"),("request_id","request")):
                    if db.execute("SELECT 1 FROM claims WHERE "+col+"=?", (headers[field],)).fetchone():
                        raise ValueError("DUPLICATE_"+col.upper())
                db.execute("INSERT INTO claims VALUES(?,?,?)",(headers["request_id"],headers["trial_id"],headers["nonce"]))
            row=db.execute("SELECT seq,receipt FROM events WHERE trial=? ORDER BY seq DESC LIMIT 1",
                           (headers["trial_id"],)).fetchone()
            if (row is None and seq!=1) or (row and (row[0]!=seq-1 or json.loads(row[1])["current_event_hash"]!=prev)):
                raise ValueError("WITNESS_ROLLBACK")
            db.execute("INSERT INTO events VALUES(?,?,?,?)",(headers["trial_id"],seq,k,canonical(obj).decode()))
            db.execute("COMMIT")
        except BaseException:
            db.execute("ROLLBACK");raise
        self.headers=headers; self.last=obj
        if k=="STEP_ENTRY": self.slot=p["reservation_id"]
        return obj
    def crash(self,reason):
        if self.last is None or self.last["kind"] in FINAL: return
        last=self.last
        self.append({"kind":"CRASH","payload":{"reason":reason,
            "outcome":"OUTCOME_UNKNOWN" if last["kind"]=="STEP_ENTRY" else "PERMANENTLY_CLOSED",
            "automatic_retry":False},"headers":self.headers,
            "previous":last["current_event_hash"],"sequence":last["sequence"]+1})

def send(d):
    sys.stdout.buffer.write(canonical(d)+b"\n");sys.stdout.buffer.flush()

def main():
    sess=None
    try:
        sess=Session(Path(sys.argv[1]), process_identity(os.getppid()))
        send({"hello":sess.public,"observer_identity":sess.identity,"domain":DOMAIN})
        for line in sys.stdin.buffer:
            msg=json.loads(line)
            if msg.get("stop"): break
            if process_identity(os.getppid())!=sess.owner: raise ValueError("PARENT_CHANGED")
            event=sess.append(msg)
            send({"event":event})
    except Exception as e:
        try: send({"error":type(e).__name__+":"+str(e)})
        except BrokenPipeError: pass
    finally:
        if sess is not None:
            sess.crash("PARENT_EOF_OR_PROTOCOL_FAILURE")
            sess.db.close()
if __name__=="__main__": main()
