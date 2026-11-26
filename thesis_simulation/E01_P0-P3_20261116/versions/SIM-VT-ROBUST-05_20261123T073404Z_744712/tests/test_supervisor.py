"""Deterministic synthetic contract tests. These numbers have no physical safety authority."""
from dataclasses import replace
from pathlib import Path
import csv,json,sys,unittest
R=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(R/'safety_supervisor'))
from supervisor import ORDER,Policy,Supervisor
STEP=2_000_000
HASH='a'*64
FIXTURE=Policy(path_sha256=HASH,reference_count=80,step_ns=STEP,scenario='SYNTHETIC_TEST_ONLY',
 arm_abs_rad=(.01,)*6,finger_abs_m=(.001,)*2,common_abs_m=.00008,differential_abs_m=.00008,
 clearance_budget_m=.001,vision_age_ns=2*STEP,tactile_age_ns=STEP,feedback_age_ns=STEP,clearance_age_ns=STEP,
 ack_wall_ns=STEP,freeze_wall_ns=STEP,settle_wall_ns=2*STEP,velocity_band=(.001,)*8,
 stop_dwell_sim_ns=STEP,max_drift=(.0002,)*8,max_closing_m=.0001)
EVENTS=[];CASES=[]
def sample(k,index=None,**kw):
    sim=(10+k)*STEP
    r=dict(clock_id='fixture_1_sim',step=k,index=k if index is None else index,sim_ns=sim,wall_ns=400_000_000+k*STEP,path_hash=HASH,
           actual=[0.]*6+[-.025,.025],reference=[0.]*6+[-.025,.025],velocity=[0.]*8,
           axis_order=list(ORDER),finger_reference_matches=True,controller='RUNNING',clearance_m=.03,vision_state='VALID',tactile_state='VALID')
    for name in ['vision','tactile','feedback','clearance']:r[name+'_stamp']=dict(clock_id=r['clock_id'],sample_ns=sim,delivered_ns=sim)
    r.update(kw);return r
def freeze(k,idx=1,**kw):
    r=sample(k,idx,controller='STOPPING',ack_id='epoch',frozen_id='epoch',latched_index=idx,**kw)
    r['latched_reference']=list(r['reference']);return r
def stopped():
    return [sample(0,stop_request_id='epoch'),freeze(1),freeze(2)]
def offset(r,axis,x):
    r['actual'][axis]+=x;return r
def aged(r,name,steps):
    r[name+'_stamp']['sample_ns']-=steps*STEP;return r
def run_case(name,rows,reason,status,policy=FIXTURE):
    s=Supervisor(policy);outs=[s.evaluate(r) for r in rows]
    result=outs[-1]
    assert result['decision']==status,(name,result,status)
    if reason is not None:assert reason in result['reasons'],(name,result,reason)
    assert all(not o['physical_motion_permission'] and not o['actuator_dispatch'] for o in outs)
    assert all(not o['unknown'] or o['decision']!='ALLOW' for o in outs)
    CASES.append(dict(case=name,source='synthetic',expected=status,reason=reason,observed=result['decision'],passed=True,events=len(outs)))
    EVENTS.extend(dict(case=name,input=r,output=o) for r,o in zip(rows,outs));return result
class SafetyTests(unittest.TestCase):
    def test_contract(self):
        normal=[sample(k) for k in range(5)];run_case('NORMAL_CAUSAL_SEQUENCE',normal,None,'ALLOW')
        for joint in (1,2):run_case('JOINT%d'%(joint+1),[offset(sample(0),joint,.011)],'JOINT%d_ERROR'%(joint+1),'STOP')
        for i,k in [(6,'LEFT'),(7,'RIGHT')]:run_case(k+'_FINGER',[offset(sample(0),i,.0012)],k+'_FINGER_ERROR','STOP')
        run_case('COMMON',[offset(offset(sample(0),6,.00009),7,.00009)],'FINGER_COMMON_DRIFT','STOP')
        run_case('DIFFERENTIAL',[offset(offset(sample(0),6,-.00009),7,.00009)],'FINGER_DIFFERENTIAL_DRIFT','STOP')
        run_case('CLEARANCE_DROP',[sample(0),sample(1,clearance_m=.0009)],'CLEARANCE_INSUFFICIENT','REJECT_COLLISION_RISK')
        run_case('CLEARANCE_BOUNDARY',[sample(0,clearance_m=.001)],'CLEARANCE_INSUFFICIENT','REJECT_COLLISION_RISK')
        run_case('VISUAL_STALE',[aged(sample(0),'vision',3)],'VISION_STALE','REJECT_STALE')
        run_case('TACTILE_STALE',[aged(sample(0),'tactile',2)],'TACTILE_STALE','REJECT_STALE')
        run_case('FEEDBACK_LOSS',[sample(0,actual=None,feedback_stamp=None)],'FEEDBACK_MISSING','REJECT_STALE')
        run_case('CLOCK_SKIPPED',[sample(0),sample(2,1)],'CLOCK_DISCONTINUITY','REJECT_STALE')
        run_case('PATH_HASH_CHANGE',[sample(0),sample(1,path_hash='b'*64)],'PATH_HASH_MISMATCH','REJECT_INVALID')
        run_case('FINGER_MAPPING',[sample(0,axis_order=list(ORDER[:6])+[ORDER[7],ORDER[6]])],'AXIS_FINGER_ORDER_MISMATCH','REJECT_INVALID')
        run_case('WRONG_FINGER_REFERENCE',[sample(0,finger_reference_matches=False)],'FINGER_REFERENCE_MISMATCH','REJECT_INVALID')
        run_case('SOURCE_CLOCK_MISMATCH',[sample(0,vision_stamp=dict(sample_ns=0,delivered_ns=0,clock_id='other'))],'VISION_CLOCK_DOMAIN_OR_STAMP','REJECT_INVALID')
        r=sample(0);r['vision_stamp']['delivered_ns']=r['sim_ns']+1
        run_case('FUTURE_DELIVERY',[r],'VISION_NONCAUSAL','REJECT_INVALID')
        run_case('STOP_NO_ACK',[sample(0,stop_request_id='epoch'),sample(1),sample(2)],'ACK_TIMEOUT','STOP')
        run_case('ACK_NO_FREEZE',[sample(0,stop_request_id='epoch'),sample(1,ack_id='epoch'),sample(2),sample(3)],'REFERENCE_NOT_FROZEN','STOP')
        run_case('WRONG_ACK',[sample(0,stop_request_id='epoch'),sample(1,ack_id='other')],'WRONG_STOP_ACK_ID','REJECT_INVALID')
        run_case('FREEZE_NOT_PROVEN',[sample(0,stop_request_id='epoch'),sample(1,ack_id='epoch',frozen_id='epoch')],'UNVERIFIED_FROZEN_EIGHT_AXIS_REFERENCE','REJECT_INVALID')
        run_case('MOVING_AFTER_FREEZE',[sample(0,stop_request_id='epoch')]+[freeze(i,velocity=[.002]+[0.]*7) for i in range(1,5)],'MOTION_AFTER_FREEZE_TIMEOUT','STOP')
        r=offset(offset(freeze(2),6,.000065),7,-.000065)
        run_case('STATIONARY_ARM_CLOSING_FINGERS',[sample(0,stop_request_id='epoch'),freeze(1),r],'FINGERS_CONTINUED_CLOSING','STOP')
        run_case('REFERENCE_ADVANCED',[sample(0,stop_request_id='epoch'),freeze(1),freeze(2,2)],'REFERENCE_OR_TRAJECTORY_ADVANCED_AFTER_FREEZE','STOP')
        held=run_case('CONFIRMED_HOLD',stopped(),'STOP_LATCHED_HOLD','HOLD')
        assert held['confirmed_quiet_feedback_sim_ns'] is not None
        run_case('POST_STOP_DRIFT',stopped()+[offset(freeze(3),0,.00035)],'POST_STOP_DRIFT','STOP')
        run_case('VELOCITY_AFTER_STOP',stopped()+[freeze(3,velocity=[.002]+[0.]*7)],'VELOCITY_AFTER_STOP','STOP')
        r=freeze(2);r['feedback_stamp']['sample_ns']-=STEP
        no_new=run_case('REUSED_STOP_SAMPLE',[sample(0,stop_request_id='epoch'),freeze(1),r],'WAITING_FOR_NEW_STOP_FEEDBACK','STOP')
        assert no_new['confirmed_quiet_feedback_sim_ns'] is None
        run_case('CLEARANCE_MISSING',[sample(0,clearance_m=None)],'CLEARANCE_UNOBSERVED','UNKNOWN')
        run_case('UNFROZEN_POLICY',[sample(0)],'UNFROZEN_CLEARANCE_BUDGET_M','UNKNOWN',replace(FIXTURE,clearance_budget_m=None))
        run_case('NO_AUTO_REARM',[sample(0,vision_state='UNKNOWN'),sample(1)],'PREVIOUS_DENIAL_LATCHED','HOLD')
        run_case('NAN_INPUT',[offset(sample(0),0,float('nan'))],'ACTUAL_INVALID_8AXIS','REJECT_INVALID')
        run_case('BAD_CONTROLLER',[sample(0,controller='FAULT')],'CONTROLLER_STATE_INVALID','REJECT_INVALID')
        run_case('NEGATIVE_CLEARANCE',[sample(0,clearance_m=-.0001)],'CLEARANCE_INSUFFICIENT','REJECT_COLLISION_RISK')
        unsafe=sample(0);unsafe['axis_order']=42
        run_case('BAD_AXIS_SCHEMA',[unsafe],'AXIS_FINGER_ORDER_MISMATCH','REJECT_INVALID')
        run_case('LATE_ACK',[sample(0,stop_request_id='epoch'),sample(1),sample(2,ack_id='epoch')],'ACK_LATE','STOP')
        run_case('LATE_FREEZE',[sample(0,stop_request_id='epoch'),sample(1,ack_id='epoch'),sample(2),freeze(3,idx=3)],'REFERENCE_FREEZE_LATE','STOP')
    def test_policy(self):
        for field,bad in [('ack_wall_ns',-1),('velocity_band',(0,)*7),('clearance_budget_m',float('inf')),('path_sha256','bad')]:
            with self.assertRaises(ValueError):replace(FIXTURE,**{field:bad})
if __name__=='__main__':
    res=unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(SafetyTests))
    if not res.wasSuccessful():raise SystemExit(1)
    # JSON has no NaN token. Preserve the exact injected value as a named nonfinite diagnostic.
    def portable(x):
        if isinstance(x,float) and x!=x:return 'NaN (injected nonfinite)'
        if isinstance(x,dict):return {k:portable(v) for k,v in x.items()}
        if isinstance(x,list):return [portable(v) for v in x]
        return x
    for name,obj in [('cases.json',CASES),('events.json',portable(EVENTS)),('synthetic_policy.json',FIXTURE.__dict__)]:
        with (R/'tests'/name).open('x') as f:json.dump(obj,f,indent=2,ensure_ascii=False,allow_nan=False);f.write('\n')
    print('Validated',len(CASES),'diagnostic cases,',len(EVENTS),'timestamped decisions; 4 invalid policy cases.')
