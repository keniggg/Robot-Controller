"""Pinned-signature witness client; isolated local software fixture lifecycle."""
import contextlib
import fcntl
import hashlib
import json
import multiprocessing as mp
import os
import secrets
import ssl
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey
from .off_guest_witness_verifier import PROD,TEST,ZERO,check_binding,digest,enc,must,pub,verify,verify_chain
from .off_guest_witness_server import serve_fixture,sync_dir

class FixtureEndpoint(str):
    """Public URL serializes without the ephemeral test transport credential."""
    pass

class FixtureService:
    def __init__(self,service_dir):
        self.directory=Path(service_dir);self.key=Ed25519PrivateKey.generate()
        pk=pub(self.key)
        self.pin={"domain":TEST,"service_id":"fixture-"+secrets.token_hex(8),"ledger_id":secrets.token_hex(16),
                  "public_key_hex":pk.hex(),"key_fingerprint":hashlib.sha256(pk).hexdigest(),"max_age_ns":120_000_000_000}
        self._token=secrets.token_hex(32);self.port=0;self.proc=None
    def start(self):
        must(self.proc is None or not self.proc.is_alive(),"SERVICE_ALREADY_RUNNING")
        ctx=mp.get_context("fork");reader,writer=ctx.Pipe(False)
        self.proc=ctx.Process(target=serve_fixture,args=(self.directory,self.pin,self.key,self._token,writer,self.port))
        self.proc.start();writer.close()
        try:
            must(reader.poll(4),"SERVER_START_TIMEOUT");ans=reader.recv()
        finally:reader.close()
        self.port=ans["port"];self.epoch=ans["epoch"];self.endpoint=FixtureEndpoint("http://127.0.0.1:"+str(self.port))
        self.endpoint.test_credential=self._token
        return self
    def stop(self):
        if self.proc and self.proc.is_alive():self.proc.terminate()
        if self.proc:self.proc.join(3)
    def restart(self):self.stop();return self.start()
    def __enter__(self):return self.start()
    def __exit__(self,*args):self.stop()

def save(path,value,exclusive=False):
    if exclusive:
        fd=os.open(str(path),os.O_WRONLY|os.O_NOFOLLOW|os.O_CREAT|os.O_EXCL,0o600);tmp=path
    else:
        tmp=path.with_name(path.name+"."+secrets.token_hex(8)+".tmp")
        fd=os.open(str(tmp),os.O_WRONLY|os.O_CREAT|os.O_EXCL,0o600)
    with os.fdopen(fd,"wb") as f:f.write(enc(value));f.flush();os.fsync(f.fileno())
    if not exclusive:os.replace(tmp,path)
    sync_dir(path.parent)

class WitnessClient:
    def __init__(self,endpoint,pin,local_client_dir,tls_context=None):
        self.endpoint=endpoint;self.pin=dict(pin);self.tls=tls_context
        u=urllib.parse.urlsplit(endpoint)
        if self.pin.get("domain")==TEST:
            must(u.scheme=="http" and u.hostname=="127.0.0.1" and getattr(endpoint,"test_credential",None),"FIXTURE_TRANSPORT_ONLY")
        else:
            must(self.pin.get("domain")==PROD and u.scheme=="https" and isinstance(tls_context,ssl.SSLContext)
                 and tls_context.verify_mode==ssl.CERT_REQUIRED and tls_context.check_hostname,"PRODUCTION_TRANSPORT_UNBOUND")
        self.dir=Path(local_client_dir);self.dir.mkdir(parents=True,exist_ok=True)
        self.stage="NEW";self.pending=None;self.receipt=None;self.lockfile=None
        self.owner=os.getpid();self.epoch=None
    def _post(self,op,data):
        headers={"Content-Type":"application/json"}
        if self.pin["domain"]==TEST:headers["X-Fixture-Credential"]=self.endpoint.test_credential
        req=urllib.request.Request(str(self.endpoint)+"/"+op,data=enc(data),headers=headers)
        # Do not send test credentials to proxies or follow HTTP redirects.
        class NoRedirect(urllib.request.HTTPRedirectHandler):
            def redirect_request(self,*args): return None
        handlers=[urllib.request.ProxyHandler({}),NoRedirect()]
        if self.tls:handlers.append(urllib.request.HTTPSHandler(context=self.tls))
        try:
            with urllib.request.build_opener(*handlers).open(req,timeout=3) as r:
                value=r.read(2097153);must(len(value)<=2097152,"RESPONSE_TOO_LARGE")
                return json.loads(value)
        except urllib.error.HTTPError as e:
            try:detail=json.loads(e.read(4096))["deny"]
            except Exception:detail=str(e.code)
            raise RuntimeError("REMOTE_DENY:"+str(detail))
    @contextlib.contextmanager
    def _guard(self,stage):
        must(os.getpid()==self.owner,"CLIENT_PROCESS_CHANGED")
        try:
            must(self.stage==stage,"TRANSACTION_PERMANENTLY_CLOSED_OR_WRONG_STAGE")
            yield
        except Exception as e:
            self.stage="CLOSED"
            if self.lockfile:
                try:save(self.lockfile.with_suffix(".closed"),{"reason":str(e),"automatic_retry":False,
                         "remote_commit":"OUTCOME_UNKNOWN_VERIFY_EXTERNALLY"},exclusive=True)
                except OSError:pass
            raise RuntimeError(str(e)) from e
    def _floor(self):
        f=self.dir/"verified_head.json"
        return json.loads(f.read_text()) if f.is_file() else {"seq":0,"tip":ZERO,"epoch":0}
    def _remember(self,seq,tip,epoch,anchors):
        with (self.dir/"head.lock").open("a+b") as f:
            fcntl.flock(f,fcntl.LOCK_EX);old=self._floor()
            must(seq>=old["seq"] and epoch>=old["epoch"],"EXTERNAL_SEQUENCE_OR_EPOCH_ROLLBACK")
            must(anchors.get(old["seq"])==old["tip"],"OLD_CHECKPOINT_NOT_IN_SIGNED_PROOF")
            save(self.dir/"verified_head.json",{"seq":seq,"tip":tip,"epoch":epoch,"pin":self.pin["key_fingerprint"]})
    def challenge(self,binding):
        with self._guard("NEW"):
            check_binding(binding);b=dict(binding); token=secrets.token_hex(32)
            path=self.dir/(digest(b["trial_id"])+".attempt")
            save(path,{"binding":digest(b),"owner_pid":self.owner,"retry":False},exclusive=True);self.lockfile=path
            floor=self._floor();must("pin" not in floor or floor["pin"]==self.pin["key_fingerprint"],"PIN_CHANGED")
            ans=self._post("challenge",{"binding":b,"client_challenge":token,"floor":{"seq":floor["seq"],"tip":floor["tip"]}})
            verify(ans,self.pin,"CHALLENGE")
            must(ans["client_challenge"]==token and ans["binding_digest"]==digest(b) and len(ans["challenge"])==64,"OLD_CHALLENGE")
            seq,tip=verify_chain(ans["proof"],floor["seq"],floor["tip"],self.pin)
            must((seq,tip)==(ans["sequence"],ans["current_event_hash"]),"EXTERNAL_CHALLENGE_TIP_PROOF")
            anchors={floor["seq"]:floor["tip"]};anchors.update({e["sequence"]:e["current_event_hash"] for e in ans["proof"]})
            self._remember(seq,tip,ans["external_boot_epoch"],anchors)
            self.pending=dict(ans);self.binding_digest=digest(b);self.epoch=ans["external_boot_epoch"];self.stage="CHALLENGED"
            return ans
    def reserve(self,binding,challenge):
        with self._guard("CHALLENGED"):
            must(digest(binding)==self.binding_digest and challenge==self.pending,"OLD_CHALLENGE_OR_BINDING")
            verify(challenge,self.pin,"CHALLENGE")
            ans=self._post("reserve",{"binding":binding,"challenge":challenge["challenge"],
                                       "client_challenge":challenge["client_challenge"]})
            verify(ans,self.pin,"RESERVATION")
            must(all(ans[k]==v for k,v in binding.items()) and ans["binding_digest"]==self.binding_digest,"RESERVATION_BINDING")
            must(ans["sequence"]==challenge["sequence"]+1 and ans["previous_event_hash"]==challenge["current_event_hash"]
                 and ans["external_boot_epoch"]==self.epoch and ans["challenge"]==challenge["challenge"] and
                 ans["client_challenge"]==challenge["client_challenge"],"RESERVATION_HEAD_OR_REPLAY")
            self._remember(ans["sequence"],ans["current_event_hash"],self.epoch,
                {challenge["sequence"]:challenge["current_event_hash"],ans["sequence"]:ans["current_event_hash"]})
            save(self.lockfile.with_suffix(".receipt"),ans,exclusive=True)
            self.receipt=dict(ans);self.stage="RESERVED";return ans
    def confirm(self,binding,reservation):
        with self._guard("RESERVED"):
            must(digest(binding)==self.binding_digest and reservation==self.receipt,"CONFIRM_BINDING_OR_RECEIPT")
            challenge=secrets.token_hex(32)
            ans=self._post("confirm",{"binding":binding,"reservation_hash":reservation["current_event_hash"],
                                      "client_challenge":challenge})
            verify(ans,self.pin,"HEAD")
            must(ans["external_boot_epoch"]==self.epoch,"SERVICE_RESTARTED")
            must(ans["client_challenge"]==challenge and ans["binding_digest"]==self.binding_digest,"STALE_SIGNED_HEAD")
            must(ans["reservation_sequence"]==reservation["sequence"] and ans["reservation_hash"]==reservation["current_event_hash"],"RESERVATION_CHANGED")
            s,h=verify_chain(ans["proof"],reservation["sequence"],reservation["current_event_hash"],self.pin)
            must((s,h)==(ans["sequence"],ans["current_event_hash"]),"EXTERNAL_TIP_PROOF")
            anchors={reservation["sequence"]:reservation["current_event_hash"]};anchors.update({e["sequence"]:e["current_event_hash"] for e in ans["proof"]})
            self._remember(s,h,self.epoch,anchors);return ans
