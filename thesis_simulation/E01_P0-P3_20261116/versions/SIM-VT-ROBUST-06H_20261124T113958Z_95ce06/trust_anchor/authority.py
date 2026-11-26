"""Dedicated evidence-only signer process. Keys are held in process memory, never serialized."""
import argparse,array,ctypes,os,signal,socket,sys,time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from trust_anchor.codec import *
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey

def connect(role):
    s=socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET)
    s.settimeout(10);s.connect(SOCK+role);return s

def run(role):
    must(role in ('release','witness'),'non-execution roles only')
    ctypes.CDLL(None).prctl(4,0,0,0,0)  # PR_SET_DUMPABLE
    private=Ed25519PrivateKey.generate()
    key=pub(private)
    pk=ROOT/'trust_anchor'/('release_candidate.pub' if role=='release' else 'test_witness.pub')
    disk(pk,key)
    save(pk.with_suffix('.identity.json'),dict(signer_role=role,public_file=pk.name,sha256=sha(key),pid=os.getpid(),
         scope=RELEASE if role=='release' else [TEST,RESERVE],source='isolated qualification process, local-host test custody',
         export_private=False,production_grants=0,hardware_backed=False))
    sock=socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET)
    sock.bind(SOCK+role);sock.listen(32)
    if role=='witness':signal.signal(signal.SIGCHLD,signal.SIG_IGN)
    print(role,sha(key),flush=True)
    while True:
        c,_=sock.accept()
        with c:
            try:
                pid,uid,gid=peer(c)
                must(uid==os.getuid(),'peer uid')
                first=c.recv(196608);msg=read_json(first)
                if msg.get('action')=='stop':
                    send(c,{'ok':True});return
                if role=='release':
                    must(msg.get('action')=='seal','no general signing interface')
                    p=ROOT/'release_candidate/RELEASE_CANDIDATE_MANIFEST.json'
                    b=p.read_bytes();m=read_json(b)
                    must(isinstance(m,dict) and len(b)>500 and sha(b)==msg['sha256'],'manifest mismatch')
                    claim=dict(domain=RELEASE,manifest_sha256=sha(b),purpose='RELEASE_EVIDENCE_ONLY')
                    env=sign(private,claim,RELEASE)
                    save(ROOT/'trust_anchor/RELEASE_CANDIDATE_SIGNATURE.json',env)
                    verify(env,key,sha(key),RELEASE)
                    send(c,{'ok':True,'manifest_sha256':sha(b),'public_sha256':sha(key)});return
                must(msg.get('action')=='start' and msg.get('mode')=='SOFTWARE_SUBSTITUTE','no native observer service on this host')
                child=os.fork()
                if child==0:
                    sock.close()
                    try:
                        from independent_observer.server import session
                        session(c,msg,pid,private)
                        os._exit(0)
                    except BaseException as e:
                        try:send(c,{'ok':False,'reason':str(e)})
                        except OSError:pass
                        os._exit(2)
            except Exception as e:
                try:send(c,{'ok':False,'reason':str(e)})
                except OSError:pass
def seal():
    p=ROOT/'release_candidate/RELEASE_CANDIDATE_MANIFEST.json';d=sha(p.read_bytes())
    with connect('release') as c:
        send(c,{'action':'seal','sha256':d});out=recv(c)
    must(out.get('ok'),out);print(json.dumps(out))
if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('action',choices=['serve','seal','stop']);parser.add_argument('role',choices=['release','witness'],nargs='?',default='release')
    a=parser.parse_args()
    if a.action=='serve':run(a.role)
    elif a.action=='seal':seal()
    else:
        with connect(a.role) as s:send(s,{'action':'stop'}); print(recv(s))
