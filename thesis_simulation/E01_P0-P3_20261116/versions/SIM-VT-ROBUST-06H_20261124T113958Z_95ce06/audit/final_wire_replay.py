"""Run the same compiled channel.o as the positive candidate against the actual Python parent encoder."""
import os
import socket
import subprocess
import sys
import time
import uuid
from pathlib import Path
from p0 import ROOT,read,sha,put,check
sys.path.insert(0,str(ROOT))
from parent_child_handshake import wire
from persistent_ledger.store import encode,sha as bytes_sha
DEST=ROOT/'fault_injection/native_wire'
EXE=DEST/'wire_fixture'
def case(label,expect):
    address='06h-wire-'+uuid.uuid4().hex
    with socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET) as server:
        server.settimeout(3);server.bind('\0'+address);server.listen(1)
        child=subprocess.Popen([EXE,address],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
        received=None
        try:
            with server.accept()[0] as s:
                wire.peer(s,child.pid);s.settimeout(2)
                prep=wire.now();expiry=time.time_ns()+2_000_000_000
                deadline=prep+350_000_000
                if label=='deadline_equal_at_prepare':deadline=prep
                if label=='expiry_equal_at_prepare':expiry=time.time_ns()
                p=dict(trial_id='wire-fixture',parent_pid=os.getpid(),child_pid=child.pid,ticket_sha256='a'*64,
                    prepared_ns=prep,deadline_mono_ns=deadline,expires_at_ns=expiry)
                child.stdin.write(' '.join(map(str,[prep,deadline,expiry,bytes_sha(encode(p)),p['ticket_sha256']]))+'\n');child.stdin.flush()
                received=s.recv(512)
                if received:
                    check(received==wire.grant_request(p),'C++ FINAL1 vs Python encoder')
                    now=wire.now();raw=wire.grant(p,{'parent_ack_ns':now})
                    if label=='wrong_digest':raw=raw.replace(bytes_sha(encode(p)).encode(),b'0'*64)
                    if label=='different_deadline':raw=raw.replace(str(deadline).encode(),str(deadline+1).encode())
                    if label=='trailing_field':raw+=b' 0'
                    if label=='missing_grant':s.shutdown(socket.SHUT_RDWR)
                    elif label=='late_grant':time.sleep(.38)
                    else:wire.send(s,raw)
                    out,err=child.communicate(timeout=2)
                else:out,err=child.communicate(timeout=2)
        finally:
            if child.poll() is None:child.kill();child.wait()
        observed='ACCEPTED' if child.returncode==0 and out.startswith('ACK ') else err.strip()
        check(observed==expect,(label,expect,observed))
        return dict(case=label,observed=observed,passed=True,received_final1=bool(received),
            kernel_peer_pid_checked=True,child_exit=child.returncode,real_steps=0)
def main():
    DEST.mkdir(exist_ok=True);c=read(ROOT/'audit/input_identity.json')['compiler']
    ob=ROOT/'one_shot_build/channel.o';cpp=ROOT/'audit/final_wire_fixture.cpp'
    args=[c,'-std=c++17','-O2','-DROBUST06H_BUDGET=1','-I'+str(ROOT/'release_candidate/native'),str(cpp),str(ob),'-o',str(EXE)]
    subprocess.run(args,check=True)
    deps=subprocess.check_output(['readelf','-d',str(EXE)],text=True)
    sym=subprocess.check_output(['nm','-D',str(EXE)],text=True)
    check(all(word not in deps+sym for word in ['mujoco','mj_step','libfcl','roscpp']),'unsafe fixture dependency')
    results=[case(k,v) for k,v in [('legal','ACCEPTED'),('missing_grant','NO_FINAL_ACK'),('wrong_digest','GRANT_BINDINGS'),
        ('different_deadline','GRANT_DEADLINE_OR_EXPIRY'),('trailing_field','GRANT_FIELDS'),('late_grant','NO_FINAL_ACK'),
        ('deadline_equal_at_prepare','EXPIRED_BEFORE_PARENT_FINAL'),('expiry_equal_at_prepare','EXPIRED_BEFORE_PARENT_FINAL')]]
    put(DEST/'results.json',dict(suite='06H compiled IPC only',cases=results,channel_object_sha256=sha(ob),fixture_sha256=sha(EXE),
        encoder_sha256=sha(ROOT/'parent_child_handshake/wire.py'),source_sha256=sha(cpp),compiler_args=args,dependencies=deps,
        imports=sym,actual_native_step_calls=0))
if __name__=='__main__':main()
