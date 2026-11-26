"""No-model independent witness service. Only TEST_SIGNING can reserve in this release."""
import fcntl
import hashlib
import hmac
import json
import os
import secrets
import sqlite3
import time
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from pathlib import Path
from .off_guest_witness_verifier import TEST,ZERO,check_binding,digest,enc,must,sign

def sync_dir(path):
    d=os.open(str(path),os.O_RDONLY|os.O_DIRECTORY)
    try:os.fsync(d)
    finally:os.close(d)

class Ledger:
    def __init__(self,directory,pin,signer):
        self.root=Path(directory);self.root.mkdir(parents=True,exist_ok=True)
        self.file=self.root/"witness.sqlite"; marker=self.root/"provisioned"
        self.pin=pin;self.key=signer
        self.exclusion=(self.root/"service.lock").open("a+b");fcntl.flock(self.exclusion,fcntl.LOCK_EX|fcntl.LOCK_NB)
        must(marker.exists()==self.file.exists(),"EXTERNAL_STORE_PARTIAL")
        new=not marker.exists();s=self.connect()
        if new:
            s.executescript("""BEGIN IMMEDIATE;
              CREATE TABLE meta(ledger TEXT, fingerprint TEXT, epoch INTEGER);
              CREATE TABLE challenge(token TEXT PRIMARY KEY,binding TEXT,client_nonce TEXT UNIQUE,
                  epoch INTEGER,seq INTEGER,tip TEXT,expires INTEGER,used INTEGER DEFAULT 0);
              CREATE TABLE reservations(seq INTEGER PRIMARY KEY,request TEXT UNIQUE,trial TEXT UNIQUE,
                  nonce TEXT UNIQUE,build TEXT UNIQUE,hash TEXT UNIQUE,receipt TEXT);
              COMMIT;""")
            s.execute("INSERT INTO meta VALUES(?,?,0)",(pin["ledger_id"],pin["key_fingerprint"]))
            with marker.open("xb") as f:f.write(enc({"ledger":pin["ledger_id"]}));f.flush();os.fsync(f.fileno())
            sync_dir(self.root)
        s.execute("BEGIN IMMEDIATE")
        ledger,fp,epoch=s.execute("SELECT ledger,fingerprint,epoch FROM meta").fetchone()
        must((ledger,fp)==(pin["ledger_id"],pin["key_fingerprint"]),"EXTERNAL_STORE_BINDING_CHANGED")
        self.epoch=epoch+1;s.execute("UPDATE meta SET epoch=?",(self.epoch,));s.commit();s.close()
    def connect(self):
        db=sqlite3.connect(str(self.file),timeout=4,isolation_level=None)
        db.execute("PRAGMA synchronous=FULL");return db
    @staticmethod
    def head(s):
        return s.execute("SELECT seq,hash FROM reservations ORDER BY seq DESC LIMIT 1").fetchone() or (0,ZERO)
    @staticmethod
    def check_free(s,b):
        for field,col in (("request_id","request"),("trial_id","trial"),("nonce","nonce"),("build_id","build")):
            must(not s.execute("SELECT 1 FROM reservations WHERE "+col+"=?",(b[field],)).fetchone(),"USED_"+field.upper())
    def handle(self,op,msg):
        must(self.pin["domain"]==TEST,"FORMAL_AUTHORIZATION_UNBOUND")
        b=msg["binding"];check_binding(b); bh=digest(b)
        s=self.connect();s.execute("BEGIN IMMEDIATE")
        try:
            seq,tip=self.head(s)
            if op=="challenge":
                self.check_free(s,b)
                cn=msg["client_challenge"]
                must(isinstance(cn,str) and len(cn)==64,"CLIENT_CHALLENGE")
                floor=msg["floor"];n=floor["seq"]
                must(type(n)==int and 0<=n<=seq,"EXTERNAL_SEQUENCE_ROLLBACK")
                stored=ZERO if n==0 else s.execute("SELECT hash FROM reservations WHERE seq=?",(n,)).fetchone()
                if n:stored=stored[0] if stored else None
                must(stored==floor["tip"],"EXTERNAL_HEAD_CHANGED")
                proof=[json.loads(v[0]) for v in s.execute("SELECT receipt FROM reservations WHERE seq>? ORDER BY seq",(n,))]
                token=secrets.token_hex(32)
                out=sign(self.key,self.pin,"CHALLENGE",self.epoch,dict(challenge=token,binding_digest=bh,
                   client_challenge=cn,sequence=seq,current_event_hash=tip,proof=proof))
                s.execute("INSERT INTO challenge(token,binding,client_nonce,epoch,seq,tip,expires) VALUES(?,?,?,?,?,?,?)",
                   (token,bh,cn,self.epoch,seq,tip,out["expires_utc_ns"]))
            elif op=="reserve":
                token=msg["challenge"];row=s.execute("SELECT binding,client_nonce,epoch,seq,tip,expires,used FROM challenge WHERE token=?",(token,)).fetchone()
                must(row is not None,"UNKNOWN_CHALLENGE");must(row[6]==0,"CHALLENGE_USED")
                must(row[0]==bh and row[1]==msg["client_challenge"],"CHALLENGE_BINDING")
                must(row[2]==self.epoch and time.time_ns()<row[5],"CHALLENGE_EXPIRED_OR_OLD_EPOCH")
                self.check_free(s,b)
                must(row[3:5]==(seq,tip),"EXTERNAL_HEAD_CHANGED")
                out=sign(self.key,self.pin,"RESERVATION",self.epoch,dict(b,challenge=token,
                   client_challenge=row[1],consumed_build_budget=1,consumed_step_budget=0,
                   binding_digest=bh,sequence=seq+1,previous_event_hash=tip))
                s.execute("INSERT INTO reservations VALUES(?,?,?,?,?,?,?)",(seq+1,b["request_id"],b["trial_id"],
                           b["nonce"],b["build_id"],out["current_event_hash"],enc(out).decode()))
                s.execute("UPDATE challenge SET used=1 WHERE token=?",(token,))
            elif op=="confirm":
                row=s.execute("SELECT seq,hash,receipt FROM reservations WHERE trial=?",(b["trial_id"],)).fetchone()
                must(row is not None and row[1]==msg["reservation_hash"] and json.loads(row[2])["binding_digest"]==bh,
                     "RESERVATION_ABSENT_OR_REPLACED")
                proofs=[json.loads(v[0]) for v in s.execute("SELECT receipt FROM reservations WHERE seq>? ORDER BY seq",(row[0],))]
                out=sign(self.key,self.pin,"HEAD",self.epoch,dict(binding_digest=bh,client_challenge=msg["client_challenge"],
                    sequence=seq,current_event_hash=tip,reservation_sequence=row[0],reservation_hash=row[1],proof=proofs))
            else:raise RuntimeError("UNKNOWN_OP")
            s.commit();return out
        finally:
            if s.in_transaction:s.rollback()
            s.close()

def serve_fixture(directory,pin,key,token,ready,preferred_port=0):
    ledger=Ledger(directory,pin,key)
    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            try:
                must(hmac.compare_digest(self.headers.get("X-Fixture-Credential",""),token),"FIXTURE_CLIENT_IDENTITY")
                size=int(self.headers.get("Content-Length","0"));must(0<size<100000,"LENGTH")
                req=json.loads(self.rfile.read(size));out=ledger.handle(self.path.lstrip("/"),req);code=200
            except Exception as e:out={"deny":str(e)};code=409
            data=enc(out);self.send_response(code);self.send_header("Content-Length",str(len(data)));self.end_headers()
            try:self.wfile.write(data)
            except BrokenPipeError:pass
        def log_message(self,*args): pass
    class Server(ThreadingHTTPServer):allow_reuse_address=True
    with Server(("127.0.0.1",preferred_port),Handler) as srv:
        ready.send({"port":srv.server_port,"epoch":ledger.epoch,"pid":os.getpid()});ready.close();srv.serve_forever()

def serve_production_locked(address,tls_context):
    """External mTLS transport adapter. This release explicitly has no production enrollment."""
    import ssl
    must(tls_context.verify_mode==ssl.CERT_REQUIRED,"MTLS_REQUIRED")
    class Locked(BaseHTTPRequestHandler):
        def do_POST(self):
            self.send_response(403);self.end_headers();self.wfile.write(b'{"deny":"FORMAL_AUTHORIZATION_UNBOUND"}')
        def log_message(self,*args):pass
    with ThreadingHTTPServer(address,Locked) as srv:
        srv.socket=tls_context.wrap_socket(srv.socket,server_side=True);srv.serve_forever()
