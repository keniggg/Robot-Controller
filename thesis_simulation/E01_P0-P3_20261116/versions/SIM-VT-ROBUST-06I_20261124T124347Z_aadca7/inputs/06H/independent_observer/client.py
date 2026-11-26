"""Parent witness channel and dedicated worker event channel. No simulator imports."""
import array, os, socket, stat
from pathlib import Path
from trust_anchor.codec import *
TEST_PIN='d437ed6381ae11eecc553919ef8627899cd1ef49bd8e2b7c10f2d81fe3dc7dc6'
RELEASE_PIN='2f9edc7d660b270efa74136efb52cbd4b54c15313e6b90059f8013ab33b77a08'
ETC=Path('/etc/robot-controller/sim-vt-robust-06h')
def native_public():
    paths=[ETC/'production-witness.pub',ETC/'production-witness.sha256',ETC/'production-authority.pub']
    for path in [*reversed(ETC.parents), ETC, *paths]:
        st=path.lstat()
        must(st.st_uid==0 and not st.st_mode&0o022 and not path.is_symlink(),'untrusted system witness location')
    key=paths[0].read_bytes();pin=paths[1].read_text().strip()
    must(len(key)==32 and sha(key)==pin and pin not in {TEST_PIN,RELEASE_PIN} and paths[2].read_bytes()!=key,'external witness key binding')
    return key,pin
def checked(s):
    response=recv(s);must(response.get('ok') is True,response.get('reason','witness denied'));return response
def send_worker_event(fd,event,payload):
    with socket.socket(fileno=os.dup(fd)) as s:
        s.settimeout(12);send(s,{'action':'event','event':event,'payload':payload});return checked(s)
class WitnessClient:
    def __init__(self,outdir,freeze_path,ledger_dir,trial_id,ticket_sha256,mode='SOFTWARE_SUBSTITUTE',nonce=None,edge_id=None,release_manifest_sha256=None):
        native=mode=='NATIVE'
        must(native or mode=='SOFTWARE_SUBSTITUTE','evidence mode')
        self.key,self.pin=native_public() if native else ((ROOT/'trust_anchor/test_witness.pub').read_bytes(),TEST_PIN)
        self.domain=PROD_RESERVE if native else RESERVE
        self.s=socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET)
        self.s.settimeout(15)
        self.w=None
        try:
            endpoint='/run/robot-controller/sim-vt-robust-06h/production-witness.sock' if native else SOCK+'witness'
            self.s.connect(endpoint)
            if native:must(peer(self.s)[1]==0,'independent system witness peer')
            self.msg=dict(action='start',mode=mode,trial_id=trial_id,ticket_sha256=ticket_sha256,nonce=nonce or os.urandom(16).hex(),edge_id=edge_id or trial_id,
                outdir=str(Path(outdir).resolve()),freeze_path=str(Path(freeze_path).resolve()),ledger_dir=str(Path(ledger_dir).resolve()),release_manifest_sha256=release_manifest_sha256 or sha(b'SOFTWARE_SUBSTITUTE_ONLY'))
            must(not native or release_manifest_sha256,'missing release binding')
            send(self.s,self.msg)
            local,self.w=socket.socketpair(socket.AF_UNIX,socket.SOCK_SEQPACKET)
            with local:
                local.setsockopt(socket.SOL_SOCKET,socket.SO_PASSCRED,1)
                self.s.sendmsg([b'WORKER_CHANNEL'],[(socket.SOL_SOCKET,socket.SCM_RIGHTS,array.array('i',[local.fileno()]))])
            self.worker_fd=self.w.fileno();self.ready=checked(self.s)
        except BaseException:
            self.close();raise
    def bind_child(self,pid):
        self.w.close();self.w=None
        send(self.s,{'action':'bind','pid':pid});answer=checked(self.s)
        self.reservation=answer['reservation'];claim=verify(self.reservation,self.key,self.pin,self.domain)
        freeze=Path(self.msg['freeze_path']).read_bytes()
        expect=dict(parent_pid=os.getpid(),worker_pid=pid,boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),freeze_sha256=sha(freeze),state_sha256=read_json(freeze)['identities']['initial_state_hash'],status='PERMANENTLY_RESERVED')
        expect.update({k:self.msg[k] for k in ('trial_id','nonce','edge_id','ticket_sha256','release_manifest_sha256')})
        must(all(claim.get(k)==v for k,v in expect.items()) and type(claim['reservation_seq']) is int and claim['reservation_seq']>0,'reservation scope')
        return self.reservation
    def record(self,event,payload):
        send(self.s,{'action':'event','event':event,'payload':payload});return checked(self.s)
    def finish(self,exitcode,packet):
        send(self.s,{'action':'finish','exitcode':exitcode,'packet':packet});receipt=checked(self.s)
        claim=verify(receipt['attestation'],self.key,self.pin,TEST if self.domain==RESERVE else 'SIM-VT-ROBUST-06H/PRODUCTION_WITNESS/v1')
        expected='SOFTWARE_SUBSTITUTE_WITNESSED' if self.domain==RESERVE else 'NATIVE_WITNESSED'
        must(claim['reservation_sha256']==sha(canonical(self.reservation)) and claim['verdict']==expected,'final attestation')
        return receipt
    def close(self):
        if getattr(self,'w',None) is not None:self.w.close()
        if getattr(self,'s',None) is not None:self.s.close()
