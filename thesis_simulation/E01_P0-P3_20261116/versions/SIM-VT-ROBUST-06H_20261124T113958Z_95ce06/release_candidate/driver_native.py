"""Normal candidate gate. Issuer/witness identity can only come from the independently provisioned system deployment."""
import json
import os
from pathlib import Path
from persistent_ledger.store import encode, need, sha
from parent_child_handshake.checks import ROOT, frozen
from trust_anchor.codec import verify, RELEASE
from independent_observer.client import ETC, native_public, RELEASE_PIN, TEST_PIN

LEDGER=Path('/var/lib/robot-controller/sim-vt-robust-06h/ledger')
EDGE='SIM-VT-ROBUST-06H/FIRST_2MS'


def trusted(path):
    for item in [*reversed(path.parents),path]:
        s=item.lstat()
        need(s.st_uid==0 and not s.st_mode & 0o022 and not item.is_symlink(), 'UNTRUSTED_DEPLOYMENT:'+str(item))
    return path.read_bytes()


def approved():
    # This release embeds an XML loader. A signed MJB and a reviewed MJB-only future binary are required
    # before the native proof can claim zero compiler-internal time integration.
    raise ValueError('NATIVE_ADMISSION_BLOCKED_XML_COMPILER_NO_QUALIFIED_MJB')


def proposed_external_deployment():
    issuer=trusted(ETC/'production-authority.pub')
    ip=trusted(ETC/'production-authority.sha256').decode().strip()
    need(len(issuer)==32 and sha(issuer)==ip and ip not in (RELEASE_PIN,TEST_PIN),'ISSUER_NOT_INDEPENDENT')
    native_public()
    trial=trusted(ETC/'approved-trial-id').decode('ascii').strip()
    raw=(ROOT/'release_candidate/RELEASE_CANDIDATE_MANIFEST.json').read_bytes()
    digest=sha(raw)
    key=(ROOT/'trust_anchor/release_candidate.pub').read_bytes()
    seal=json.loads((ROOT/'trust_anchor/RELEASE_CANDIDATE_SIGNATURE.json').read_bytes())
    cert=verify(seal,key,RELEASE_PIN,RELEASE)
    need(cert['manifest_sha256']==digest and cert['purpose']=='RELEASE_EVIDENCE_ONLY','RELEASE_SIGNATURE')
    m=json.loads(raw)
    need(m['identities']==frozen()['identities'] and m['schema']=='SIM-VT-ROBUST-06H/release-manifest/v1','RELEASE_SCHEMA')
    for name,h in m['members'].items():
        path=ROOT/name
        need(path.resolve()==path and ROOT in path.parents and sha(path.read_bytes())==h,'RELEASE_MEMBER:'+name)
    for name,h in m['dependencies'].items():
        path=Path(name)
        need(path.is_absolute() and sha(path.read_bytes())==h,'DEPENDENCY:'+name)
    return trial,digest,issuer


def check_deployment(ctx):
    trial,digest,key=approved()
    need(ctx['trial_id']==trial and ctx['bundle_hash']==digest and ctx['issuer_public_hex']==key.hex() and
         Path(ctx['ledger_dir'])==LEDGER and ctx['edge_id']==EDGE and ctx['mode']=='NATIVE' and
         ctx.get('fault') is None, 'DEPLOYED_POLICY_MISMATCH')
    return trial


class NativePlant:
    def __init__(self,ctx):
        check_deployment(ctx)
        from release_candidate.native.adapter import NativeBackend
        self.backend=NativeBackend(budget=1)
    def __getattr__(self,name):
        return getattr(self.backend,name)
    def status(self):
        entered,returned=self.backend.call_counts()
        return dict(owner=self.backend.owner_ok(),queue=self.backend.queue_depth(),stop=self.backend.stop_latched(),entries=entered,returns=returned)
    def commit(self,ctx,p,sock,observer):
        from independent_observer.client import send_worker_event
        # Child process has no observer signing key. Grant is read by C++ itself on a credentialled socket.
        ticket=ctx['ticket']
        self.backend.commit(encode(ticket['claims']),ticket['signature_hex'],p['ticket_sha256'],p['state_sha256'],sock.fileno(),sha(encode(p)),p['fcl_sha256'])
        stamps=self.backend.times()
        for event,fields in [('NATIVE_STEP_ENTERED',('step_enter_ns','final_gate_ns','ticket_verified_ns')),
                             ('STEP_RETURNED',('step_return_ns',)),('STOP_LATCHED',('stop_latched_ns',))]:
            send_worker_event(observer,event,{k:stamps[k] for k in fields})
