"""New fault cases. The original writer runs on a private Python array fixture, never on MjData."""
import csv, hashlib, json, sys, threading
from pathlib import Path
import numpy as np
R=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(R/'controller_integration'))
from frozen import PREP,digest,native_writer
from native_port import Port
from stop_owner import Clock, EightAxisOwner, Policy
from stop_owner_adapter import ReferenceSchedule
from measurement_clearance import PairRoster
from measurement_geometry import state_digest
DT=2000000
class Mirror:
    def __init__(self,start):
        self.ctrl=np.asarray(start).copy(); self.writer=native_writer()
        self.count=0; self.intervals=0; self.step_hook=None;self.cap=None;self.bound=None
    def _bind_port(self,port):
        if self.cap is not None:raise ValueError('second_port')
        self.cap=object();self.bound=port;return self.cap
    def echo(self):return tuple(self.ctrl)
    def check(self,scope,step):
        if scope!='software':raise ValueError('software only')
    def emit(self,v,step,*,capability=None):
        if capability is None or capability is not self.cap or not self.bound._lock._is_owned():raise ValueError('missing_control_owner_capability')
        self.writer(None,None,self,range(8),range(8),v)
        self.count+=1
    def _physics_step_at_authorized_boundary(self,step,*,capability=None):
        if capability is None or capability is not self.cap or not self.bound._lock._is_owned():raise ValueError('missing_control_owner_capability')
        if self.step_hook:self.step_hook()
        self.intervals+=1 # no dynamics or model
class Trial:
    def __init__(self,name,sc,domain):
        self.name=name;self.k=0;self.offset=0;self.sc=sc;self.lo=domain['lower'];self.hi=domain['upper']
        self.ids=dict(model_hash=digest(PREP/'models/stop_bench/model.xml'),scene_hash=digest(PREP/'models/stop_bench/scene_contract.json'),path_hash=sc.path_hash,source_state_hash=hashlib.sha256(('software fixture:'+str(sc.at(0))).encode()).hexdigest(),trial_id='software-fault06a-'+name)
        self.roster=PairRoster(PREP/'geometry/pair_roster.csv')
        self.rawpairs=[dict(geom_i=a,geom_j=b,collision=0,distance_m=.10) for a,b in sorted(self.roster.pairs)]
        self.m=Mirror(sc.at(0))
        self.o=EightAxisOwner(self.ids,sc,self.clock(),policy=Policy(.01,.0001,.0002,6000000,20000000,40000000,.0005,.00002,'frozen synthetic unit policy; not physical'),authorization=dict(scope='software_dry_run',trial_id=self.ids['trial_id'],path_hash=sc.path_hash))
        self.port=Port(self.o,self.m,self.ids,dict(lo=self.lo,hi=self.hi,feedback_age_ns=5*DT, clearance_floor_m=.01,roster_sha256=self.roster.sha256,stop_excursion_lo=[.0001]*8,stop_excursion_hi=[.0001]*8,stop_and_hold_max_steps=50),self.clock(),scope='software',wall_reader=self.wall)
    def wall(self):
        self.offset+=1;return 1000000000+self.k*DT+self.offset
    def clock(self):return Clock(self.k,self.k*DT,self.wall())
    def read(self,k=None,edit=None,vel=None,q=None):
        if k is not None:self.k=k
        q=tuple(self.m.ctrl if q is None else q);c=self.clock()
        ids=dict(model_hash=self.ids['model_hash'],scene_hash=self.ids['scene_hash'],source_step=self.k,q8_sha256=state_digest(q))
        raw=dict(**ids,required_set_sha256=self.roster.sha256,rows=[dict(x) for x in self.rawpairs])
        rep=self.roster.summarize(raw,ids)
        row=dict(**self.ids,q_actual8=q,dq_actual8=tuple([0.]*8 if vel is None else vel),ctrl8=self.m.echo(),source_step=self.k,sim_ns=c.sim_ns,sample_wall_ns=c.wall_ns,clearance=rep,pair_evidence=raw)
        if edit:edit(row)
        return self.port.feedback(c,self.ids,row)
    def until(self,k):
        self.read(0)
        for i in range(1,k+1):
            self.read(i)
            tok=self.port.prepare(self.clock())
            assert self.port.commit(tok,self.clock(),self.ids)['status']=='COMMITTED_SOFTWARE'
    def stop(self):
        return self.port.stop('S',self.clock(),self.ids)
    def hold(self):
        for k in range(self.k+1,self.k+7):
            self.read(k)
        assert self.o.events[-1]['state']=='HOLDING'
CASES=['mid_leg_stop','safe_waypoint_1_stop','safe_waypoint_2_stop','freeze_all_eight','fingers_fixed_stop','fenced_old_command','local_domain_exit','stop_tube_hits_boundary','clearance_below_floor','one_FCL_pair_missing','FCL_wrong_step','late_feedback','motion_after_settled','position_drift_in_hold','arm_still_fingers_closing','fingers_still_arm_moving','one_inflight_publication','same_boundary_no_extra_interval','identity_mismatch']
def execute(name,c,w1,w2):
    if name in CASES[:6]:
        k={'mid_leg_stop':max(1,w1//2),'safe_waypoint_1_stop':w1,'safe_waypoint_2_stop':w2}.get(name,1)
        c.until(k)
        before=c.m.echo(); old=c.port.prepare(Clock(k+1,(k+1)*DT,c.wall()))
        assert c.stop()['status']=='STOP' and c.port.commit(old,c.clock(),c.ids)['reason']=='latched_replay_rejected'
        assert c.m.echo()==before==c.sc.at(k) and c.o.lease() is None
        assert before[-2:]==c.sc.at(0)[-2:]
        return
    if name in ['local_domain_exit','stop_tube_hits_boundary']:
        q=np.array(c.sc.at(0));q[0]=c.hi[0]+(.00001 if name=='local_domain_exit' else -.00001)
        out=c.read(0,q=q)
        wanted='actual_outside_local_domain' if name=='local_domain_exit' else 'stop_reachable_set_near_boundary'
        assert out['reason']==wanted
    elif name in ['clearance_below_floor','one_FCL_pair_missing','FCL_wrong_step','late_feedback','identity_mismatch']:
        def edit(row):
            if name=='one_FCL_pair_missing':row['pair_evidence']['rows'].pop()
            elif name=='FCL_wrong_step':row['pair_evidence']['source_step']+=1
            elif name=='late_feedback':row['sample_wall_ns']-=6*DT
            elif name=='identity_mismatch':row['scene_hash']='0'*64
            else:
                row['pair_evidence']['rows'][0]['distance_m']=.0002
                row['clearance']=c.roster.summarize(row['pair_evidence'],row['pair_evidence'])
        out=c.read(0,edit=edit)
        assert out['status']=='BLOCKED'
    elif name in ['motion_after_settled','position_drift_in_hold']:
        c.until(1);c.stop();c.hold()
        vel=[0.]*8;q=np.array(c.sc.at(1))
        if name=='motion_after_settled':vel[0]=.03
        else:q[6]+=.00003
        assert c.read(c.k+1,vel=vel,q=q)['status']=='BLOCKED'
    elif name in ['arm_still_fingers_closing','fingers_still_arm_moving']:
        c.until(1);c.stop()
        v=[0.]*8
        if name=='arm_still_fingers_closing':v[6:]=[.001,-.001]
        else:v[0]=.03
        for k in range(2,8):c.read(k,vel=v)
        assert c.o.events[-1]['state']==('ARM_SETTLED' if name=='arm_still_fingers_closing' else 'FINGER_SETTLED')
        assert not any(x['event']=='all_settled' for x in c.o.events)
        return
    elif name=='same_boundary_no_extra_interval':
        c.read(0);c.port._published.set()
        assert c.port.one_interval(c.clock())['reason']=='request_published_step_withheld' and c.m.intervals==0
        c.stop();return
    elif name=='one_inflight_publication':
        c.read(0);entered=threading.Event();release=threading.Event();stop_result=[]
        def wait():
            entered.set()
            if not release.wait(2):raise RuntimeError('barrier timeout')
        c.m.step_hook=wait
        t=threading.Thread(target=lambda:c.port.one_interval(c.clock()));t.start();assert entered.wait(2)
        u=threading.Thread(target=lambda:stop_result.append(c.stop()));u.start()
        assert c.port._published.wait(2);release.set();t.join(2);u.join(2)
        assert not t.is_alive() and not u.is_alive() and stop_result[0]['status']=='STOP' and c.m.intervals==1
        return
    else:raise AssertionError(name)
    assert c.port.prepare(c.clock()) is None and c.o.events[-1]['state']=='FAULT' and c.m.count<=1

def main():
    domain=json.loads((R/'local_safe_domain/local_safe_domain.json').read_bytes())
    path=R/'bench_trajectory/bench_path.npz'
    sc=ReferenceSchedule.from_frozen_path(path,digest(path))
    rows=np.array([sc.at(i) for i in range(len(sc))])
    dx=rows[:,0]-rows[0,0];w1=int(dx.argmax());w2=int(dx.argmin())
    assert 0<w1<w2<len(sc) and np.all(rows[:,-2:]==rows[0,-2:]) and np.array_equal(rows[0],rows[-1])
    import argparse
    ap=argparse.ArgumentParser();ap.add_argument('--output',type=Path,default=R/'tests/local_cases');out=ap.parse_args().output;out.mkdir(exist_ok=False)
    results=[]
    with (out/'owner_events.jsonl').open('x') as f,(out/'port_events.jsonl').open('x') as port:
        for name in CASES:
            c=Trial(name,sc,domain)
            try:execute(name,c,w1,w2);ok=True;msg=''
            except Exception as ex:
                import traceback
                msg=traceback.format_exc();ok=False
            events=c.o.events
            for e in events:f.write(json.dumps(dict(case=name,kind='software_fixture',**e),allow_nan=False)+'\n')
            for e in c.port.journal:port.write(json.dumps(dict(case=name,kind='software_fixture',**e),allow_nan=False)+'\n')
            results.append(dict(case=name,status='PASS' if ok else 'FAIL',stop_state=events[-1]['state'],last_reason=c.port.journal[-1]['reason'] if c.port.journal else '',last_step=c.k,synthetic_writes=c.m.count,synthetic_intervals=c.m.intervals,native_writes=0,physical_steps=0,error=msg))
    with (out/'cases.csv').open('x',newline='') as f:
        w=csv.DictWriter(f,fieldnames=results[0]);w.writeheader();w.writerows(results)
    report=dict(count=len(results),passed=sum(x['status']=='PASS' for x in results),assay='signed synthetic feedback with exact bench trajectory rows and original writer operating only on Python array',held_finger_m=rows[0,-2:].tolist(),path_rows=len(sc),path_sha256=sc.path_hash,waypoint_1_index=w1,waypoint_2_index=w2,case_ids=CASES,physical_steps=0,native_writes=0)
    (out/'summary.json').write_text(json.dumps(report,indent=2));print(json.dumps(report))
    for x in results:
        if x['error']:print(x['case'],x['error'])
    return report['passed']!=report['count']
if __name__=='__main__':sys.exit(main())
