"""06F isolated child entry, fixed zero-operation vocabulary and current manifests."""
from common import *
import socket,signal,ctypes,time
sys.path.insert(0,str(W))
from backend import private_state,static_fcl,validate_fcl,check_intent
from ownership import exercise
from identity import check
from bench_clock import read_clock,feedback_is_current
def worker(fd,parent,auth):
    if ctypes.CDLL(None).prctl(1,signal.SIGKILL,0,0,0)!=0 or os.getppid()!=parent:raise RuntimeError('PARENT_LOST_EARLY')
    from monitor import helpers,verify_request,read_claim
    h=helpers();req=verify_request(auth);read_claim(req,parent)
    check_intent(req['intent']);check(req)
    case=req['case']
    with socket.socket(fileno=fd) as pipe,private_state() as s:
        snapshot=s.snapshot();tfs=s.transforms();fcl,qsha=static_fcl(s);trial=req['trial'];out=W/'sessions'/trial
        # Qualification checks use the received result, with deliberate removal for the software negative control.
        if case=='missing_fcl':fcl=fcl[:-1]
        expected=[(int(r['i']),int(r['j'])) for r in read_csv(src(P,'geometry/pair_roster.csv')) if r['relation']=='must_check']
        validate_fcl(fcl,expected)
        snapshot['transform_payload_sha256']=hashlib.sha256(tfs.tobytes()).hexdigest()
        worst=min(fcl,key=lambda r:float(r['distance_m']))
        compact=dict(pairs=len(fcl),collisions=0,min_m=float(worst['distance_m']),pair=[worst['geometry1'],worst['geometry2']],query_sha256=qsha,source_state=snapshot['state_sha256'])
        if case=='normal':
            store(out/'private_state.json',snapshot);dump_csv(out/'native_fcl.csv',fcl);store(out/'native_fcl.json',compact)
        h.packet(pipe,dict(event='ready',trial=trial,clock=read_clock(),pairs=len(fcl),min_m=compact['min_m'],state_sha256=snapshot['state_sha256']))
        ping=h.read(pipe,read_clock()+h.cfg['startup_ns'])
        if (ping['trial'],ping['event'])!=(trial,'poll'):raise ValueError('WRONG_TRIAL')
        if case=='timeout':time.sleep(.55)
        now=read_clock();fresh=now if case!='stale_feedback' else now-h.cfg['response_ns']-1
        h.packet(pipe,dict(event='feedback',trial=trial,stamp=fresh,sim=s.feedback()[0],clock=read_clock()))
        msg=h.read(pipe,read_clock()+h.cfg['startup_ns'])
        if msg['trial']!=trial or msg['event']!='stop':raise ValueError('WRONG_TRIAL')
        before=read_clock();owner=exercise(s,req,case)
        h.packet(pipe,dict(event='frozen',trial='wrong' if case=='wrong_trial' else trial,observed_ns=before,clock=read_clock(),owner=owner,
            state_sha256=snapshot['state_sha256'],pairs=len(fcl),result='ZERO_MOTION',integration_enabled=False))
        if case=='parent_disconnect':
            try:h.read(pipe,msg['deadline'])
            except (OSError,ValueError,h.Fail):return 42
    return 0
if __name__=='__main__':
    if len(sys.argv)!=5 or sys.argv[1]!='--isolated-zero':raise SystemExit('06F zero-motion private worker: normal entry is watchdog/monitor.py')
    try:code=worker(int(sys.argv[2]),int(sys.argv[3]),sys.argv[4])
    except Exception as exc:
        print(type(exc).__name__+':'+str(exc),file=sys.stderr,flush=True);code=70
    raise SystemExit(code)
